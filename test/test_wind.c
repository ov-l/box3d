// SPDX-FileCopyrightText: 2026 obhi-d
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#define TIME_STEP ( 1.0f / 60.0f )
#define STORM 45.0f

static b3BodyId CreateAirborneBody( b3WorldId worldId )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	bodyDef.enableSleep = false;
	return b3CreateBody( worldId, &bodyDef );
}

// One shape gets the wind it gets on its own
static int BodyWindMatchesShapeTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 5.0f;
	shapeDef.filter.maskBits = 0;
	b3BoxHull box = b3MakeOffsetBoxHull( 0.5f, 0.2f, 0.8f, (b3Vec3){ 0.1f, 0.0f, 0.0f } );

	b3BodyId bodyIds[2];
	b3ShapeId shapeIds[2];
	for ( int i = 0; i < 2; ++i )
	{
		bodyIds[i] = CreateAirborneBody( worldId );
		b3Body_SetAngularVelocity( bodyIds[i], (b3Vec3){ 0.5f, 1.0f, -0.3f } );
		shapeIds[i] = b3CreateHullShape( bodyIds[i], &shapeDef, &box.base );
	}

	b3Vec3 wind = { STORM, 3.0f, -5.0f };
	b3World_Step( worldId, TIME_STEP, 1 );
	for ( int i = 0; i < 60; ++i )
	{
		b3Shape_ApplyWind( shapeIds[0], wind, 1.0f, 0.5f, true );
		b3Body_ApplyWind( bodyIds[1], wind, 1.0f, 0.5f, true );
		b3World_Step( worldId, TIME_STEP, 1 );
	}
	b3Vec3 v = b3Body_GetLinearVelocity( bodyIds[1] );
	ENSURE( v.x > 1.0f );
	ENSURE_SMALL( b3Length( b3Sub( b3Body_GetLinearVelocity( bodyIds[0] ), v ) ), 0.0001f );
	ENSURE_SMALL( b3Length( b3Sub( b3Body_GetAngularVelocity( bodyIds[0] ), b3Body_GetAngularVelocity( bodyIds[1] ) ) ), 0.0001f );

	b3DestroyWorld( worldId );
	return 0;
}

// Light bodies of many shapes are carried off by a storm but never outrun it
static int BodyWindStabilityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.maskBits = 0;

	const float drags[] = { 1.0f, 5.0f, 10.0f };
	const float densities[] = { 1.0f, 10.0f, 100.0f };
	b3BodyId bodyIds[3][3][3];
	for ( int kind = 0; kind < 3; ++kind )
	{
		for ( int i = 0; i < 3; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				b3BodyId bodyId = CreateAirborneBody( worldId );
				shapeDef.density = densities[j];
				for ( int k = 0; k < 6; ++k )
				{
					float z = 1.5f * ( (float)k - 2.5f );
					if ( kind == 0 )
					{
						b3BoxHull panel = b3MakeOffsetBoxHull( 0.05f, 0.5f, 0.5f, (b3Vec3){ 0.0f, 0.0f, z } );
						b3CreateHullShape( bodyId, &shapeDef, &panel.base );
					}
					else if ( kind == 1 )
					{
						b3Capsule pole = { { 0.0f, -0.5f, z }, { 0.3f, 0.5f, z }, 0.2f };
						b3CreateCapsuleShape( bodyId, &shapeDef, &pole );
					}
					else
					{
						b3Sphere ball = { { 0.0f, 0.0f, z }, 0.5f };
						b3CreateSphereShape( bodyId, &shapeDef, &ball );
					}
				}
				bodyIds[kind][i][j] = bodyId;
			}
		}
	}

	b3World_Step( worldId, TIME_STEP, 1 );
	for ( int step = 0; step < 600; ++step )
	{
		for ( int kind = 0; kind < 3; ++kind )
		{
			for ( int i = 0; i < 3; ++i )
			{
				for ( int j = 0; j < 3; ++j )
				{
					b3Body_ApplyWind( bodyIds[kind][i][j], (b3Vec3){ STORM, 0.0f, 0.0f }, drags[i], 0.0f, true );
				}
			}
		}
		b3World_Step( worldId, TIME_STEP, 4 );
		for ( int kind = 0; kind < 3; ++kind )
		{
			for ( int i = 0; i < 3; ++i )
			{
				for ( int j = 0; j < 3; ++j )
				{
					float speed = b3Length( b3Body_GetLinearVelocity( bodyIds[kind][i][j] ) );
					ENSURE( speed <= 1.01f * STORM / drags[i] );
				}
			}
		}
	}
	for ( int kind = 0; kind < 3; ++kind )
	{
		for ( int i = 0; i < 3; ++i )
		{
			ENSURE( b3Body_GetLinearVelocity( bodyIds[kind][i][0] ).x > 0.9f * STORM / drags[i] );
		}
	}

	b3DestroyWorld( worldId );
	return 0;
}

static int BodyWindWakeTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere ball = { b3Vec3_zero, 0.5f };
	b3CreateSphereShape( bodyId, &shapeDef, &ball );
	b3World_Step( worldId, TIME_STEP, 1 );

	b3Body_SetAwake( bodyId, false );
	b3Body_ApplyWind( bodyId, (b3Vec3){ STORM, 0.0f, 0.0f }, 1.0f, 0.0f, false );
	ENSURE( b3Body_IsAwake( bodyId ) == false );
	b3Body_ApplyWind( bodyId, (b3Vec3){ STORM, 0.0f, 0.0f }, 1.0f, 0.0f, true );
	ENSURE( b3Body_IsAwake( bodyId ) );

	b3DestroyWorld( worldId );
	return 0;
}

static int BodyWindReplayTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3Recording* recording = b3CreateRecording( 0 );
	b3World_StartRecording( worldId, recording );

	b3BodyId bodyId = CreateAirborneBody( worldId );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 5.0f;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.1f, 0.5f );
	b3Capsule pole = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 2.0f, 0.0f }, 0.1f };
	b3CreateHullShape( bodyId, &shapeDef, &box.base );
	b3CreateCapsuleShape( bodyId, &shapeDef, &pole );
	for ( int i = 0; i < 60; ++i )
	{
		b3Body_ApplyWind( bodyId, (b3Vec3){ STORM, 0.0f, (float)i }, 1.0f, 0.5f, true );
		b3World_Step( worldId, TIME_STEP, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	ENSURE( b3ValidateReplay( b3Recording_GetData( recording ), b3Recording_GetSize( recording ), 1 ) );
	b3DestroyRecording( recording );
	return 0;
}

int WindTest( void )
{
	RUN_SUBTEST( BodyWindMatchesShapeTest );
	RUN_SUBTEST( BodyWindStabilityTest );
	RUN_SUBTEST( BodyWindWakeTest );
	RUN_SUBTEST( BodyWindReplayTest );
	return 0;
}
