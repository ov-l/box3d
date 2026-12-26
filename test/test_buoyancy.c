// SPDX-FileCopyrightText: 2026 obhi-d
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <math.h>

#define WATER_DENSITY 1000.0f
#define TIME_STEP ( 1.0f / 60.0f )

static const b3Vec3 s_up = { 0.0f, 1.0f, 0.0f };

static b3WaterGrid MakeFlatGrid( int countU, int countV, float cellSize )
{
	b3WaterGrid grid = { 0 };
	grid.origin = (b3Pos){ -0.5f * countU * cellSize, 0.0f, -0.5f * countV * cellSize };
	grid.axisU = (b3Vec3){ 1.0f, 0.0f, 0.0f };
	grid.axisV = (b3Vec3){ 0.0f, 0.0f, 1.0f };
	grid.cellSizeU = cellSize;
	grid.cellSizeV = cellSize;
	grid.countU = countU;
	grid.countV = countV;
	for ( int i = 0; i < countU * countV; ++i )
	{
		grid.cells[i].normal = s_up;
		grid.cells[i].density = WATER_DENSITY;
	}
	return grid;
}

static b3BodyId CreateFloatingBody( b3WorldId worldId, b3Pos position, b3Quat rotation )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = position;
	bodyDef.rotation = rotation;
	bodyDef.linearVelocity = (b3Vec3){ 0.5f, -0.25f, 0.75f };
	bodyDef.angularVelocity = (b3Vec3){ 0.3f, 0.2f, -0.4f };
	bodyDef.enableSleep = false;
	return b3CreateBody( worldId, &bodyDef );
}

// A grid whose cells all hold the same flat water is that flat water, however the cells cut the shape
static int GridMatchesPlaneTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3Quat tilt = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 1.0f, 2.0f, 0.5f } ), 0.6f );
	b3Vec3 current = { 1.0f, 0.0f, -0.5f };
	b3Vec3 normal = b3Normalize( (b3Vec3){ 0.1f, 1.0f, -0.05f } );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 500.0f;
	shapeDef.filter.maskBits = 0;
	b3BoxHull box = b3MakeBoxHull( 3.0f, 0.5f, 1.0f );
	b3HullData* cylinder = b3CreateCylinder( 2.0f, 1.0f, -1.0f, 32 );
	b3Capsule log = { { -2.0f, 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f }, 0.4f };
	b3Sphere ball = { { 0.2f, 0.0f, 0.0f }, 0.8f };

	b3BodyId bodies[2][4];
	b3ShapeId shapes[2][4];
	for ( int i = 0; i < 2; ++i )
	{
		for ( int j = 0; j < 4; ++j )
		{
			bodies[i][j] = CreateFloatingBody( worldId, (b3Pos){ 0.2f, 0.1f, -0.1f }, tilt );
		}
		shapes[i][0] = b3CreateHullShape( bodies[i][0], &shapeDef, &box.base );
		shapes[i][1] = b3CreateHullShape( bodies[i][1], &shapeDef, cylinder );
		shapes[i][2] = b3CreateCapsuleShape( bodies[i][2], &shapeDef, &log );
		shapes[i][3] = b3CreateSphereShape( bodies[i][3], &shapeDef, &ball );
	}
	b3DestroyHull( cylinder );

	b3WaterGrid grid = MakeFlatGrid( 4, 4, 0.7f );
	for ( int i = 0; i < 16; ++i )
	{
		grid.cells[i].normal = normal;
		grid.cells[i].velocity = current;
	}

	b3World_Step( worldId, TIME_STEP, 1 );

	// No drag, so that the comparison is of volumes and centers and not of how each splits the drag
	for ( int j = 0; j < 4; ++j )
	{
		b3Shape_ApplyBuoyancy( shapes[0][j], normal, b3Pos_zero, WATER_DENSITY, current, 0.0f, 1.0f, true );
		b3Body_ApplyGridBuoyancy( bodies[1][j], &grid, 0.0f, 1.0f, true );
	}
	b3World_Step( worldId, TIME_STEP, 1 );

	for ( int j = 0; j < 4; ++j )
	{
		b3Vec3 dv = b3Sub( b3Body_GetLinearVelocity( bodies[0][j] ), b3Body_GetLinearVelocity( bodies[1][j] ) );
		b3Vec3 dw = b3Sub( b3Body_GetAngularVelocity( bodies[0][j] ), b3Body_GetAngularVelocity( bodies[1][j] ) );
		ENSURE_SMALL( b3Length( dv ), 0.0005f );
		ENSURE_SMALL( b3Length( dw ), 0.0005f );
	}

	b3DestroyWorld( worldId );
	return 0;
}

// A long hull with the water high at one end and low at the other pitches; one plane at its center would leave it level
static int GridPitchesHullTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 0.5f * WATER_DENSITY;
	b3BoxHull hull = b3MakeBoxHull( 4.0f, 0.5f, 1.0f );
	b3CreateHullShape( bodyId, &shapeDef, &hull.base );

	b3WaterGrid grid = MakeFlatGrid( 2, 1, 4.0f );
	grid.cells[0].position.y = -0.25f;
	grid.cells[1].position.y = 0.25f;

	b3World_Step( worldId, TIME_STEP, 4 );
	b3Vec3 before = b3Body_GetLinearVelocity( bodyId );
	b3Body_ApplyGridBuoyancy( bodyId, &grid, 0.0f, 0.0f, true );
	b3World_Step( worldId, TIME_STEP, 4 );

	b3Vec3 v = b3Body_GetLinearVelocity( bodyId );
	b3Vec3 w = b3Body_GetAngularVelocity( bodyId );
	ENSURE_SMALL( v.y - before.y, 0.005f );
	// 2 m^3 of water more on the +x half, at 2 m from the center
	float torque = 0.5f * 4.0f * 2.0f * WATER_DENSITY * 10.0f * 2.0f;
	float inertia = 8000.0f * ( 64.0f + 1.0f ) / 12.0f;
	ENSURE_SMALL( w.z - torque / inertia * TIME_STEP, 0.02f );
	ENSURE( w.z > 0.0f );
	ENSURE_SMALL( w.x, 0.001f );

	b3DestroyWorld( worldId );
	return 0;
}

// Half density bodies settle half submerged, and only the wet half of a grid carries
static int GridSettleTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position.y = 1.0f;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 0.5f * WATER_DENSITY;
	b3BoxHull hull = b3MakeBoxHull( 3.0f, 0.5f, 3.0f );
	b3CreateHullShape( bodyId, &shapeDef, &hull.base );

	b3WaterGrid grid = MakeFlatGrid( 3, 3, 2.0f );
	for ( int i = 0; i < 900; ++i )
	{
		b3Body_ApplyGridBuoyancy( bodyId, &grid, 2.0f, 1.0f, true );
		b3World_Step( worldId, TIME_STEP, 4 );
	}
	ENSURE_SMALL( (float)b3Body_GetPosition( bodyId ).y, 0.005f );
	ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyId ) ), 0.01f );

	for ( int i = 0; i < 9; ++i )
	{
		grid.cells[i].density = 0.0f;
	}
	b3Body_SetAwake( bodyId, false );
	b3Body_ApplyGridBuoyancy( bodyId, &grid, 2.0f, 1.0f, true );
	ENSURE( b3Body_IsAwake( bodyId ) == false );
	grid.cells[4].density = WATER_DENSITY;
	b3Body_ApplyGridBuoyancy( bodyId, &grid, 2.0f, 1.0f, false );
	ENSURE( b3Body_IsAwake( bodyId ) == false );
	b3Body_ApplyGridBuoyancy( bodyId, &grid, 2.0f, 1.0f, true );
	ENSURE( b3Body_IsAwake( bodyId ) );

	b3DestroyWorld( worldId );
	return 0;
}

// The water must not pump a light body up and down while there is little drag to hold it
static int LightBodyRestsTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 0.1f * WATER_DENSITY;
	b3BoxHull hull = b3MakeBoxHull( 0.5f, 0.2f, 0.5f );

	b3BodyId bodyIds[2];
	b3ShapeId shapeIds[2];
	for ( int i = 0; i < 2; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 10.0f * i, 0.3f, 0.0f };
		bodyIds[i] = b3CreateBody( worldId, &bodyDef );
		shapeIds[i] = b3CreateHullShape( bodyIds[i], &shapeDef, &hull.base );
	}

	b3WaterGrid grid = MakeFlatGrid( 2, 2, 0.5f );
	for ( int i = 0; i < 1200; ++i )
	{
		b3Shape_ApplyBuoyancy( shapeIds[0], s_up, b3Pos_zero, WATER_DENSITY, b3Vec3_zero, 0.5f, 0.5f, false );
		b3Body_ApplyGridBuoyancy( bodyIds[1], &grid, 0.5f, 0.5f, false );
		b3World_Step( worldId, TIME_STEP, 4 );
	}
	for ( int i = 0; i < 2; ++i )
	{
		ENSURE_SMALL( (float)b3Body_GetPosition( bodyIds[i] ).y - 0.16f, 0.005f );
		ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyIds[i] ) ), 0.02f );
	}

	b3DestroyWorld( worldId );
	return 0;
}

// Drag on a hull much lighter than the water it displaces must not overshoot, however many cells drag it
static int GridDragStabilityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyId bodyId = CreateFloatingBody( worldId, b3Pos_zero, b3Quat_identity );
	b3Body_SetLinearVelocity( bodyId, (b3Vec3){ 5.0f, 0.0f, 0.0f } );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3BoxHull hull = b3MakeBoxHull( 2.0f, 0.5f, 2.0f );
	b3CreateHullShape( bodyId, &shapeDef, &hull.base );
	b3World_Step( worldId, TIME_STEP, 1 );

	b3WaterGrid grid = MakeFlatGrid( 4, 4, 1.0f );
	for ( int i = 0; i < 16; ++i )
	{
		grid.cells[i].position.y = 10.0f;
	}
	for ( int i = 0; i < 240; ++i )
	{
		b3Body_ApplyGridBuoyancy( bodyId, &grid, 5.0f, 5.0f, true );
		b3World_Step( worldId, TIME_STEP, 1 );
		ENSURE( b3Length( b3Body_GetLinearVelocity( bodyId ) ) <= 5.1f );
		ENSURE( b3Length( b3Body_GetAngularVelocity( bodyId ) ) <= 5.0f );
	}
	ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyId ) ), 0.01f );
	ENSURE_SMALL( b3Length( b3Body_GetAngularVelocity( bodyId ) ), 0.01f );

	b3DestroyWorld( worldId );
	return 0;
}

// The same for a raft of many shapes, whose drags add up
static int RaftDragStabilityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyId bodyId = CreateFloatingBody( worldId, b3Pos_zero, b3Quat_identity );
	b3Body_SetLinearVelocity( bodyId, (b3Vec3){ 5.0f, 0.0f, 0.0f } );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	for ( int i = 0; i < 8; ++i )
	{
		b3BoxHull log = b3MakeOffsetBoxHull( 0.25f, 0.25f, 2.0f, (b3Vec3){ 0.6f * ( (float)i - 3.5f ), 0.0f, 0.0f } );
		b3CreateHullShape( bodyId, &shapeDef, &log.base );
	}
	b3World_Step( worldId, TIME_STEP, 1 );

	b3WaterGrid grid = MakeFlatGrid( 2, 2, 2.0f );
	for ( int i = 0; i < 4; ++i )
	{
		grid.cells[i].position.y = 10.0f;
	}
	for ( int i = 0; i < 240; ++i )
	{
		b3Body_ApplyGridBuoyancy( bodyId, &grid, 50.0f, 50.0f, true );
		b3World_Step( worldId, TIME_STEP, 1 );
		ENSURE( b3Length( b3Body_GetLinearVelocity( bodyId ) ) <= 5.1f );
		ENSURE( b3Length( b3Body_GetAngularVelocity( bodyId ) ) <= 5.0f );
	}
	ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyId ) ), 0.01f );
	ENSURE_SMALL( b3Length( b3Body_GetAngularVelocity( bodyId ) ), 0.01f );

	b3DestroyWorld( worldId );
	return 0;
}

static int GridReplayTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3Recording* recording = b3CreateRecording( 0 );
	b3World_StartRecording( worldId, recording );

	b3BodyId bodyId = CreateFloatingBody( worldId, b3Pos_zero, b3Quat_identity );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 0.5f * WATER_DENSITY;
	b3BoxHull hull = b3MakeBoxHull( 2.0f, 0.5f, 1.0f );
	b3CreateHullShape( bodyId, &shapeDef, &hull.base );

	b3WaterGrid grid = MakeFlatGrid( 3, 2, 1.0f );
	for ( int i = 0; i < 60; ++i )
	{
		for ( int j = 0; j < 6; ++j )
		{
			grid.cells[j].position.y = 0.2f * sinf( 0.1f * (float)i + (float)j );
		}
		b3Body_ApplyGridBuoyancy( bodyId, &grid, 1.0f, 1.0f, true );
		b3World_Step( worldId, TIME_STEP, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	ENSURE( b3ValidateReplay( b3Recording_GetData( recording ), b3Recording_GetSize( recording ), 1 ) );
	b3DestroyRecording( recording );
	return 0;
}

int BuoyancyTest( void )
{
	RUN_SUBTEST( GridMatchesPlaneTest );
	RUN_SUBTEST( GridPitchesHullTest );
	RUN_SUBTEST( GridSettleTest );
	RUN_SUBTEST( LightBodyRestsTest );
	RUN_SUBTEST( GridDragStabilityTest );
	RUN_SUBTEST( RaftDragStabilityTest );
	RUN_SUBTEST( GridReplayTest );
	return 0;
}
