#ifndef _ETVENTMODEL_H_
#define _ETVENTMODEL_H_

#include <algorithm>

namespace etvent
{
	// SLWT SDH vol. 1, sections 9.4.3/9.4.4. LOX is referenced to
	// nose-cap ambient pressure; LH2 relief is approximately 36 psia in vacuum.
	inline double ReliefLevel( double pressure, double crack, double reseat, bool& open )
	{
		if (open && (pressure <= reseat)) open = false;
		else if (!open && (pressure >= crack)) open = true;
		// Retain the model's approximate one-psi modulation, bounded by valve reseat.
		return open ? (std::clamp)( pressure - reseat, 0.0, 1.0 ) : 0.0;
	}

	inline double Vaporize( double& liquidKg, double demandKg )
	{
		const double vapor = (std::clamp)( demandKg, 0.0, liquidKg );
		liquidKg -= vapor;
		return vapor;
	}
}

#endif
