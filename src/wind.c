// SPDX-FileCopyrightText: 2026 obhi-d
// SPDX-License-Identifier: MIT

// lxe fork: wind on all shapes of a body together.

#include "body.h"
#include "core.h"
#include "math_internal.h"
#include "physics_world.h"
#include "recording.h"
#include "shape.h"
#include "solver_set.h"

#include "box3d/box3d.h"

void b3Body_ApplyWind( b3BodyId bodyId, b3Vec3 wind, float drag, float lift, bool wake )
{
	B3_CHECK_INPUT( b3IsValidVec3( wind ) );
	B3_CHECK_INPUT( b3IsValidFloat( drag ) );
	B3_CHECK_INPUT( b3IsValidFloat( lift ) );

	b3World* world = b3GetWorld( bodyId.world0 );

	// Don't apply a force if there is a zero time step. This may delay the force for one time step.
	if ( world == NULL || world->inv_dt == 0.0f )
	{
		return;
	}

	B3_REC( world, BodyApplyWind, bodyId, wind, drag, lift, wake );

	b3Body* body = b3GetBodyFullId( world, bodyId );
	if ( body->type != b3_dynamicBody || body->setIndex == b3_disabledSet )
	{
		return;
	}

	if ( body->setIndex != b3_awakeSet )
	{
		if ( wake == false )
		{
			return;
		}

		// Must wake for state to exist
		b3WakeBodyWithLock( world, body );
	}

	B3_ASSERT( body->setIndex == b3_awakeSet );

	b3BodySim* sim = b3GetBodySim( world, body );
	b3BodyState* state = b3GetBodyState( world, body );
	b3WindForces forces = { 0 };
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

		b3WindForces shapeForces = b3ComputeShapeWind( world, shape, sim, state, wind, drag, lift );
		forces.force = b3Add( forces.force, shapeForces.force );
		forces.torque = b3Add( forces.torque, shapeForces.torque );
	}

	b3AddClampedWind( world, sim, state, wind, drag, forces );
}
