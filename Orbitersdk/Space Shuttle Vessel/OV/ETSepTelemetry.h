#ifndef _ETSEPTELEMETRY_H_
#define _ETSEPTELEMETRY_H_

#include <Orbitersdk.h>

namespace etseptelemetry
{
	// The relative velocity is the inertial difference resolved in Orbiter axes.
	struct RelativeState
	{
		VECTOR3 position, velocity;
		VECTOR3 referencePosition;// ET origin relative to the fixed Orbiter mesh origin
		VECTOR3 x, y, z;// ET axes resolved in Orbiter axes (columns of the relative rotation)
		double centerDistance, interfaceGap, referenceDistance;
	};

	inline RelativeState Measure( const VECTOR3& ovPos, const VECTOR3& etPos, const VECTOR3& ovVel, const VECTOR3& etVel,
		const MATRIX3& ovRot, const MATRIX3& etRot, const VECTOR3& ovJoint, const VECTOR3& etJoint, const VECTOR3& ovReferenceOffset = _V( 0.0, 0.0, 0.0 ) )
	{
		const VECTOR3 position = tmul( ovRot, etPos - ovPos );
		const VECTOR3 referencePosition = position - ovReferenceOffset;
		return {position, tmul( ovRot, etVel - ovVel ), referencePosition,
			tmul( ovRot, _V( etRot.m11, etRot.m21, etRot.m31 ) ),
			tmul( ovRot, _V( etRot.m12, etRot.m22, etRot.m32 ) ),
			tmul( ovRot, _V( etRot.m13, etRot.m23, etRot.m33 ) ),
			length( position ), length( etJoint - ovJoint ), length( referencePosition )};
	}

	inline void ObserveMinimum( double value, double& minimum )
	{
		if ((minimum < 0.0) || (value < minimum)) minimum = value;
	}
}

#endif
