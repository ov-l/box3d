// SPDX-FileCopyrightText: 2026 obhi-d
// SPDX-License-Identifier: MIT

// lxe fork: buoyancy on a water surface that is not flat under the whole shape.

#include "body.h"
#include "core.h"
#include "math_internal.h"
#include "physics_world.h"
#include "recording.h"
#include "shape.h"
#include "solver_set.h"

#include "box3d/box3d.h"

#include <float.h>

// The water plane and one cell border along each grid axis
#define B3_MAX_CUT_PLANES 3

typedef struct b3WaterForces
{
	b3Vec3 force, torque;
	b3Vec3 dragForce, dragTorque;
	float dragCoefficient;
	float maxLeverSquared;
	float displacedMass;
	b3Matrix3 displacedInertia;
} b3WaterForces;

// The grid in the local space of a body
typedef struct b3LocalWaterGrid
{
	b3Vec3 up, axisU, axisV;
	float originU, originV;
	b3Plane planes[B3_MAX_WATER_CELLS];
} b3LocalWaterGrid;

static b3Plane b3MakeLocalWaterPlane( b3WorldTransform transform, b3Vec3 normal, b3Pos position )
{
	return (b3Plane){
		.normal = b3InvRotateVector( transform.q, normal ),
		.offset = (float)( normal.x * ( position.x - transform.p.x ) + normal.y * ( position.y - transform.p.y ) +
						   normal.z * ( position.z - transform.p.z ) ),
	};
}

static int b3GetWaterCell( float coordinate, float cellSize, int count )
{
	return b3ClampInt( (int)b3ClampFloat( floorf( coordinate / cellSize ), 0.0f, (float)( count - 1 ) ), 0, count - 1 );
}

// Moment is the volume times the centroid. The origin is on every plane, so the caps the planes leave open add nothing.
// Exact Buoyancy for Polyhedra, Game Programming Gems 6.
static float b3ClipHullVolume( b3Vec3* moment, const b3HullData* hull, const b3Plane* planes, int planeCount, b3Vec3 origin )
{
	const b3Vec3* points = b3GetHullPoints( hull );
	const b3HullFace* faces = b3GetHullFaces( hull );
	const b3HullHalfEdge* edges = b3GetHullEdges( hull );

	b3Vec3 buffers[2][B3_MAX_HULL_VERTICES + B3_MAX_CUT_PLANES];
	float volume = 0.0f;
	b3Vec3 relativeMoment = b3Vec3_zero;

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		b3Vec3* polygon = buffers[0];
		b3Vec3* clipped = buffers[1];
		int count = 0;
		int firstEdge = faces[i].edge;
		int edgeIndex = firstEdge;
		do
		{
			B3_ASSERT( count < B3_MAX_HULL_VERTICES );
			polygon[count++] = b3Sub( points[edges[edgeIndex].origin], origin );
			edgeIndex = edges[edgeIndex].next;
		}
		while ( edgeIndex != firstEdge );

		// https://en.wikipedia.org/wiki/Sutherland%E2%80%93Hodgman_algorithm
		for ( int j = 0; j < planeCount && count > 0; ++j )
		{
			b3Vec3 normal = planes[j].normal;
			int clipCount = 0;
			for ( int k = 0; k < count; ++k )
			{
				b3Vec3 p1 = polygon[k];
				b3Vec3 p2 = polygon[k + 1 < count ? k + 1 : 0];
				float s1 = b3Dot( normal, p1 );
				float s2 = b3Dot( normal, p2 );
				if ( s1 < 0.0f )
				{
					clipped[clipCount++] = p1;
				}
				// Rounding can make a sliver cross the plane more than twice
				if ( ( s1 < 0.0f ) != ( s2 < 0.0f ) && clipCount < B3_ARRAY_COUNT( buffers[0] ) - 1 )
				{
					clipped[clipCount++] = b3Lerp( p1, p2, s1 / ( s1 - s2 ) );
				}
				if ( clipCount >= B3_ARRAY_COUNT( buffers[0] ) - 1 )
				{
					break;
				}
			}
			b3Vec3* swap = polygon;
			polygon = clipped;
			clipped = swap;
			count = clipCount;
		}

		for ( int k = 2; k < count; ++k )
		{
			float tetVolume = b3Dot( polygon[0], b3Cross( polygon[k - 1], polygon[k] ) ) / 6.0f;
			volume += tetVolume;
			relativeMoment =
				b3MulAdd( relativeMoment, 0.25f * tetVolume, b3Add( polygon[0], b3Add( polygon[k - 1], polygon[k] ) ) );
		}
	}

	*moment = b3MulAdd( relativeMoment, volume, origin );
	return volume;
}

// The volume of the hull under the water plane and before the borders at u and v. A null border is not a cut.
static float b3SubmergedHullCorner( b3Vec3* moment, const b3HullData* hull, const b3LocalWaterGrid* grid, b3Plane water,
									const float* borderU, const float* borderV )
{
	b3Plane planes[B3_MAX_CUT_PLANES];
	int planeCount = 0;
	planes[planeCount++] = water;

	float u = borderU != NULL ? *borderU : b3Dot( grid->axisU, hull->center );
	float v = borderV != NULL ? *borderV : b3Dot( grid->axisV, hull->center );
	if ( borderU != NULL )
	{
		planes[planeCount++] = (b3Plane){ grid->axisU, u };
	}
	if ( borderV != NULL )
	{
		planes[planeCount++] = (b3Plane){ grid->axisV, v };
	}

	b3Vec3 base = b3Add( b3MulSV( u, grid->axisU ), b3MulSV( v, grid->axisV ) );
	float height = ( water.offset - b3Dot( water.normal, base ) ) / b3Dot( water.normal, grid->up );
	return b3ClipHullVolume( moment, hull, planes, planeCount, b3MulAdd( base, height, grid->up ) );
}

static b3SubmergedVolume b3SubmergedHullCell( const b3HullData* hull, const b3LocalWaterGrid* grid, b3Plane water,
											  const float* lowerU, const float* upperU, const float* lowerV,
											  const float* upperV )
{
	// Inclusion-exclusion over the corners of the cell, each of which cuts with planes that share a point
	b3Vec3 moment;
	float volume = b3SubmergedHullCorner( &moment, hull, grid, water, upperU, upperV );
	b3Vec3 m;
	if ( lowerU != NULL )
	{
		volume -= b3SubmergedHullCorner( &m, hull, grid, water, lowerU, upperV );
		moment = b3Sub( moment, m );
	}
	if ( lowerV != NULL )
	{
		volume -= b3SubmergedHullCorner( &m, hull, grid, water, upperU, lowerV );
		moment = b3Sub( moment, m );
	}
	if ( lowerU != NULL && lowerV != NULL )
	{
		volume += b3SubmergedHullCorner( &m, hull, grid, water, lowerU, lowerV );
		moment = b3Add( moment, m );
	}

	b3SubmergedVolume result = { 0 };
	// The terms cancel, so a sliver is only rounding and its centroid can be anywhere
	if ( volume > 1.0e-5f * hull->volume )
	{
		result.volume = volume;
		result.center = b3MulSV( 1.0f / volume, moment );
	}
	return result;
}

static void b3AddWaterForces( b3WaterForces* forces, b3SubmergedVolume submerged, float density, b3Vec3 waterVelocity,
							  float linearDrag, const b3World* world, b3Quat q, b3Vec3 localCenter, const b3BodyState* state )
{
	if ( submerged.volume <= 0.0f || density <= 0.0f )
	{
		return;
	}

	float displacedMass = density * submerged.volume;
	b3Vec3 lever = b3RotateVector( q, b3Sub( submerged.center, localCenter ) );
	b3Vec3 buoyancy = b3MulSV( -displacedMass, world->gravity );
	forces->force = b3Add( forces->force, buoyancy );
	forces->torque = b3Add( forces->torque, b3Cross( lever, buoyancy ) );

	float coefficient = linearDrag * displacedMass;
	b3Vec3 pointVelocity = b3Add( state->linearVelocity, b3Cross( state->angularVelocity, lever ) );
	b3Vec3 drag = b3MulSV( coefficient, b3Sub( waterVelocity, pointVelocity ) );
	forces->dragForce = b3Add( forces->dragForce, drag );
	forces->dragTorque = b3Add( forces->dragTorque, b3Cross( lever, drag ) );
	forces->dragCoefficient += coefficient;
	forces->maxLeverSquared = b3MaxFloat( forces->maxLeverSquared, b3LengthSquared( lever ) );
	forces->displacedMass += displacedMass;
}

static bool b3IsValidWaterGrid( const b3WaterGrid* grid )
{
	if ( grid == NULL || grid->countU < 1 || grid->countV < 1 || grid->countU > B3_MAX_WATER_CELLS ||
		 grid->countV > B3_MAX_WATER_CELLS || grid->countU * grid->countV > B3_MAX_WATER_CELLS )
	{
		return false;
	}

	if ( b3IsValidPosition( grid->origin ) == false || b3IsValidVec3( grid->axisU ) == false ||
		 b3IsValidVec3( grid->axisV ) == false || b3IsNormalized( grid->axisU ) == false ||
		 b3IsNormalized( grid->axisV ) == false || b3AbsFloat( b3Dot( grid->axisU, grid->axisV ) ) > 0.001f )
	{
		return false;
	}

	if ( b3IsValidFloat( grid->cellSizeU ) == false || b3IsValidFloat( grid->cellSizeV ) == false ||
		 grid->cellSizeU <= 0.0f || grid->cellSizeV <= 0.0f )
	{
		return false;
	}

	b3Vec3 up = b3Cross( grid->axisU, grid->axisV );
	for ( int i = 0; i < grid->countU * grid->countV; ++i )
	{
		const b3WaterCell* cell = grid->cells + i;
		if ( b3IsValidVec3( cell->normal ) == false || b3IsNormalized( cell->normal ) == false ||
			 b3IsValidPosition( cell->position ) == false || b3IsValidVec3( cell->velocity ) == false ||
			 b3IsValidFloat( cell->density ) == false || cell->density < 0.0f )
		{
			return false;
		}

		// The surface is a height over the grid
		if ( b3AbsFloat( b3Dot( cell->normal, up ) ) < 0.01f )
		{
			return false;
		}
	}
	return true;
}

static int b3FindWaterCell( const b3WaterGrid* grid, const b3LocalWaterGrid* local, b3Vec3 point )
{
	int u = b3GetWaterCell( b3Dot( local->axisU, point ) - local->originU, grid->cellSizeU, grid->countU );
	int v = b3GetWaterCell( b3Dot( local->axisV, point ) - local->originV, grid->cellSizeV, grid->countV );
	return v * grid->countU + u;
}

static b3Vec3 b3ProjectToWater( const b3LocalWaterGrid* local, b3Plane plane, b3Vec3 point )
{
	float height = ( plane.offset - b3Dot( plane.normal, point ) ) / b3Dot( plane.normal, local->up );
	return b3MulAdd( point, height, local->up );
}

static b3SubmergedVolume b3ComputeSubmergedCapsuleOnGrid( const b3Capsule* capsule, const b3WaterGrid* grid,
														   const b3LocalWaterGrid* local, float* density, b3Vec3* velocity )
{
	int index1 = b3FindWaterCell( grid, local, capsule->center1 );
	int index2 = b3FindWaterCell( grid, local, capsule->center2 );
	const b3WaterCell* cell1 = grid->cells + index1;
	const b3WaterCell* cell2 = grid->cells + index2;

	b3Plane plane = local->planes[index1];
	if ( index1 != index2 && cell1->density > 0.0f && cell2->density > 0.0f )
	{
		b3Vec3 water1 = b3ProjectToWater( local, plane, capsule->center1 );
		b3Vec3 water2 = b3ProjectToWater( local, local->planes[index2], capsule->center2 );
		b3Vec3 across = b3Sub( capsule->center2, capsule->center1 );
		float run = b3Length( b3MulSub( across, b3Dot( across, local->up ), local->up ) );
		// Under this run the capsule is upright and the line between its ends says nothing about the slope
		if ( run > capsule->radius )
		{
			b3Vec3 slope = b3Normalize( b3Sub( water2, water1 ) );
			b3Vec3 normal = b3Add( plane.normal, local->planes[index2].normal );
			plane.normal = b3Normalize( b3MulSub( normal, b3Dot( normal, slope ), slope ) );
			plane.offset = b3Dot( plane.normal, water1 );
		}
	}
	else if ( cell1->density <= 0.0f )
	{
		plane = local->planes[index2];
	}

	*density = 0.5f * ( cell1->density + cell2->density );
	*velocity = b3Lerp( cell1->velocity, cell2->velocity, 0.5f );
	if ( cell1->density <= 0.0f || cell2->density <= 0.0f )
	{
		*velocity = cell1->density > 0.0f ? cell1->velocity : cell2->velocity;
	}
	return b3ComputeSubmergedCapsule( capsule, plane );
}

static void b3AddHullWaterForces( b3WaterForces* forces, const b3HullData* hull, const b3WaterGrid* grid,
								  const b3LocalWaterGrid* local, float linearDrag, const b3World* world, b3Quat q,
								  b3Vec3 localCenter, const b3BodyState* state )
{
	const b3Vec3* points = b3GetHullPoints( hull );
	float minU = FLT_MAX, maxU = -FLT_MAX, minV = FLT_MAX, maxV = -FLT_MAX;
	for ( int i = 0; i < hull->vertexCount; ++i )
	{
		float u = b3Dot( local->axisU, points[i] ) - local->originU;
		float v = b3Dot( local->axisV, points[i] ) - local->originV;
		minU = b3MinFloat( minU, u );
		maxU = b3MaxFloat( maxU, u );
		minV = b3MinFloat( minV, v );
		maxV = b3MaxFloat( maxV, v );
	}

	int firstU = b3GetWaterCell( minU, grid->cellSizeU, grid->countU );
	int lastU = b3GetWaterCell( maxU, grid->cellSizeU, grid->countU );
	int firstV = b3GetWaterCell( minV, grid->cellSizeV, grid->countV );
	int lastV = b3GetWaterCell( maxV, grid->cellSizeV, grid->countV );

	for ( int v = firstV; v <= lastV; ++v )
	{
		float lowerV = local->originV + (float)v * grid->cellSizeV;
		float upperV = lowerV + grid->cellSizeV;
		for ( int u = firstU; u <= lastU; ++u )
		{
			int index = v * grid->countU + u;
			const b3WaterCell* cell = grid->cells + index;
			if ( cell->density <= 0.0f )
			{
				continue;
			}

			b3SubmergedVolume submerged;
			if ( firstU == lastU && firstV == lastV )
			{
				submerged = b3ComputeSubmergedHull( hull, local->planes[index] );
			}
			else
			{
				float lowerU = local->originU + (float)u * grid->cellSizeU;
				float upperU = lowerU + grid->cellSizeU;
				submerged = b3SubmergedHullCell( hull, local, local->planes[index], u > firstU ? &lowerU : NULL,
												 u < lastU ? &upperU : NULL, v > firstV ? &lowerV : NULL,
												 v < lastV ? &upperV : NULL );
			}
			b3AddWaterForces( forces, submerged, cell->density, cell->velocity, linearDrag, world, q, localCenter, state );
		}
	}
}

b3WorldTransform b3PredictFloatingTransform( b3World* world, b3Body* body )
{
	b3WorldTransform transform = b3GetBodyTransformQuick( world, body );
	const b3BodyState* state = b3GetBodyState( world, body );
	if ( state == NULL )
	{
		return transform;
	}

	float halfStep = 0.5f / world->inv_dt;
	b3Vec3 localCenter = b3GetBodySim( world, body )->localCenter;
	b3Vec3 centerOffset = b3RotateVector( transform.q, localCenter );
	transform.q = b3IntegrateRotation( transform.q, b3MulSV( halfStep, state->angularVelocity ) );
	b3Vec3 shift = b3MulAdd( centerOffset, halfStep, state->linearVelocity );
	transform.p = b3OffsetPos( transform.p, b3Sub( shift, b3RotateVector( transform.q, localCenter ) ) );
	return transform;
}

static void b3AddShapeWaterForces( b3WaterForces* forces, const b3Shape* shape, const b3WaterGrid* grid,
								   const b3LocalWaterGrid* local, float linearDrag, const b3World* world, b3Quat q,
								   b3Vec3 localCenter, const b3BodyState* state )
{
	float massBefore = forces->displacedMass;
	b3MassData unitMass;
	if ( shape->type == b3_sphereShape )
	{
		int index = b3FindWaterCell( grid, local, shape->sphere.center );
		const b3WaterCell* cell = grid->cells + index;
		b3AddWaterForces( forces, b3ComputeSubmergedSphere( &shape->sphere, local->planes[index] ), cell->density,
						  cell->velocity, linearDrag, world, q, localCenter, state );
		unitMass = b3ComputeSphereMass( &shape->sphere, 1.0f );
	}
	else if ( shape->type == b3_capsuleShape )
	{
		float density;
		b3Vec3 velocity;
		b3SubmergedVolume submerged = b3ComputeSubmergedCapsuleOnGrid( &shape->capsule, grid, local, &density, &velocity );
		b3AddWaterForces( forces, submerged, density, velocity, linearDrag, world, q, localCenter, state );
		unitMass = b3ComputeCapsuleMass( &shape->capsule, 1.0f );
	}
	else
	{
		b3AddHullWaterForces( forces, shape->hull, grid, local, linearDrag, world, q, localCenter, state );
		unitMass.mass = shape->hull->volume;
		unitMass.inertia = shape->hull->centralInertia;
	}

	float displacedMass = forces->displacedMass - massBefore;
	if ( displacedMass > 0.0f && unitMass.mass > 0.0f )
	{
		b3Matrix3 inertia = b3MulSM( displacedMass / unitMass.mass, b3RotateInertia( q, unitMass.inertia ) );
		forces->displacedInertia = b3AddMM( forces->displacedInertia, inertia );
	}
}

void b3Body_ApplyGridBuoyancy( b3BodyId bodyId, const b3WaterGrid* grid, float linearDrag, float angularDrag, bool wake )
{
	B3_CHECK_INPUT( b3IsValidWaterGrid( grid ) );
	B3_CHECK_INPUT( b3IsValidFloat( linearDrag ) && linearDrag >= 0.0f );
	B3_CHECK_INPUT( b3IsValidFloat( angularDrag ) && angularDrag >= 0.0f );

	b3World* world = b3GetWorld( bodyId.world0 );

	// Don't apply a force if there is a zero time step. This may delay the force for one time step.
	if ( world == NULL || world->inv_dt == 0.0f )
	{
		return;
	}

	B3_REC( world, BodyApplyGridBuoyancy, bodyId, *grid, linearDrag, angularDrag, wake );

	b3Body* body = b3GetBodyFullId( world, bodyId );
	if ( body->type != b3_dynamicBody || body->setIndex == b3_disabledSet )
	{
		return;
	}

	if ( body->setIndex >= b3_firstSleepingSet && wake == false )
	{
		return;
	}

	b3WorldTransform transform = b3PredictFloatingTransform( world, body );
	b3Quat q = transform.q;

	b3LocalWaterGrid local;
	local.axisU = b3InvRotateVector( q, grid->axisU );
	local.axisV = b3InvRotateVector( q, grid->axisV );
	local.up = b3Cross( local.axisU, local.axisV );
	local.originU = b3MakeLocalWaterPlane( transform, grid->axisU, grid->origin ).offset;
	local.originV = b3MakeLocalWaterPlane( transform, grid->axisV, grid->origin ).offset;
	for ( int i = 0; i < grid->countU * grid->countV; ++i )
	{
		local.planes[i] = b3MakeLocalWaterPlane( transform, grid->cells[i].normal, grid->cells[i].position );
	}

	// A sleeping body has no state and stands still
	b3BodySim* sim = b3GetBodySim( world, body );
	b3BodyState still = { 0 };
	b3BodyState* state = b3GetBodyState( world, body );
	const b3BodyState* motion = state != NULL ? state : &still;

	b3WaterForces forces = { 0 };
	int shapeId = body->headShapeId;
	while ( shapeId != B3_NULL_INDEX )
	{
		const b3Shape* shape = b3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;
		if ( shape->sensorIndex != B3_NULL_INDEX ||
			 ( shape->type != b3_sphereShape && shape->type != b3_capsuleShape && shape->type != b3_hullShape ) )
		{
			continue;
		}

		b3AddShapeWaterForces( &forces, shape, grid, &local, linearDrag, world, q, sim->localCenter, motion );
	}

	if ( forces.displacedMass <= 0.0f )
	{
		return;
	}

	if ( body->setIndex != b3_awakeSet )
	{
		b3WakeBodyWithLock( world, body );
		sim = b3GetBodySim( world, body );
		state = b3GetBodyState( world, body );
	}

	B3_ASSERT( body->setIndex == b3_awakeSet );

	// Clamp the drag of all shapes and cells together for stability, as b3Shape_ApplyBuoyancy does for one shape
	float invInertiaBound = b3MaxAbsRowSum( sim->invInertiaWorld );
	float k = sim->invMass + invInertiaBound * forces.maxLeverSquared;
	float scale = 1.0f;
	if ( k * forces.dragCoefficient > world->inv_dt )
	{
		scale = world->inv_dt / ( k * forces.dragCoefficient );
	}

	b3Vec3 force = b3MulAdd( forces.force, scale, forces.dragForce );
	b3Vec3 torque = b3MulAdd( forces.torque, scale, forces.dragTorque );

	float inertiaBound = b3MaxAbsRowSum( forces.displacedInertia );
	if ( angularDrag > 0.0f && inertiaBound > 0.0f )
	{
		float coefficient = angularDrag;
		if ( invInertiaBound > 0.0f )
		{
			float linearShare = scale * forces.dragCoefficient * forces.maxLeverSquared;
			float maxAngular = b3MaxFloat( 0.0f, world->inv_dt / invInertiaBound - linearShare );
			coefficient = b3MinFloat( coefficient, maxAngular / inertiaBound );
		}
		torque = b3MulSub( torque, coefficient, b3MulMV( forces.displacedInertia, state->angularVelocity ) );
	}

	sim->force = b3Add( sim->force, force );
	sim->torque = b3Add( sim->torque, torque );
}
