/******* SSV File Modification Notice *******
Date         Developer
2020/03/20   GLS
2020/06/20   GLS
2021/06/18   GLS
2021/06/26   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/03/29   GLS
2022/03/31   GLS
2022/04/02   GLS
2022/04/26   GLS
2022/05/19   GLS
2022/08/05   GLS
2022/08/21   GLS
2022/09/29   GLS
2022/12/02   indy91
2022/12/23   GLS
2023/02/16   indy91
********************************************/
#include "SimpleGPCSoftware.h"
#include "../../Atlantis.h"
#include "../../vc/MDU.h"
#include "../IDP.h"
#include "SimpleFCOS_IO.h"
#include <sstream>


namespace dps
{

SimpleGPCSoftware::SimpleGPCSoftware(SimpleGPCSystem* _gpc, const std::string& _ident)
: pGPC(_gpc), ident(_ident)
{
}

SimpleGPCSoftware::~SimpleGPCSoftware()
{
}

void SimpleGPCSoftware::Realize()
{
}

void SimpleGPCSoftware::OnPreStep(double simt, double simdt, double mjd)
{
}

void SimpleGPCSoftware::OnPostStep(double simt, double simdt, double mjd)
{
}

void SimpleGPCSoftware::OnPropagate(double simt, double simdt, double mjd)
{
}

bool SimpleGPCSoftware::OnMajorModeChange(unsigned int newMajorMode)
{
	return false;
}

bool SimpleGPCSoftware::OnParseLine(const char* keyword, const char* value)
{
	return false;
}

void SimpleGPCSoftware::OnSaveState(FILEHANDLE scn) const
{
}

bool SimpleGPCSoftware::ExecPressed(int spec)
{
	return false;
}

SimpleGPCSoftware* SimpleGPCSoftware::FindSoftware(const std::string& identifier) const
{
	return pGPC->FindSoftware(identifier);
}

void SimpleGPCSoftware::PrintCommonHeader(const char* header, vc::MDU* pMDU) const
{
	char cbuf[200];
	char cspecbuf[4];
	char cdispbuf[4];
	char cUplink[3];
	unsigned short usDay, usHour, usMinute, usSecond;
	strcpy_s(cUplink, "  ");
	strcpy_s(cspecbuf, "   ");
	strcpy_s(cdispbuf, "   ");

	if(pMDU->GetIDP()->GetSpec() != dps::MODE_UNDEFINED)
	{
		sprintf_s(cspecbuf, 4, "%03d", pMDU->GetIDP()->GetSpec());
	}
	if(pMDU->GetIDP()->GetDisp() != dps::MODE_UNDEFINED)
	{
		sprintf_s(cdispbuf, 4, "%03d", pMDU->GetIDP()->GetDisp());
	}

	if (GetGPC()->IsBFS()) GetGPC()->GetBfsClockFields( usDay, usHour, usMinute, usSecond );// BFS keeps its own GMT/MET clock (never PASS GPC 1 clock after engage)
	else STS()->GetGPCClock(1, usDay, usHour, usMinute, usSecond);// PASS GMT until liftoff, MET after

	//Todo: GPC count their own MET independent of the MTU
	// TODO set digit following MM number, currently hardcoded to '1', to the number of the OPS display (ENTRY TRAJ X, or VERT SIT Y, etc...)
	sprintf_s(cbuf, 200, "%03d1/%03s/%3s  %-16s  %2s %1d %03d/%02d:%02d:%02d",
		GetMajorMode(),
		cspecbuf,
		cdispbuf,
		header,
		cUplink,
		pGPC->GetPhysicalID(),
		usDay, usHour, usMinute, usSecond);


	pMDU->mvprint(1, 0, cbuf);
	if (GetGPC()->IsBFS()) pMDU->mvprint( 34, 1, "BFS", dps::DEUATT_OVERBRIGHT );// BFS in overbright directly below the GPC indicator (COM 2.6)
}

bool SimpleGPCSoftware::GetIntegerSigned( const char *data, int &num ) const
{
	char* stmp = NULL;
	int itmp = strtol( data, &stmp, 10 );

	if ((strlen( data ) > 0) && (strlen( stmp ) == 0))
	{
		num = itmp;
		return true;
	}
	else return false;
}

bool SimpleGPCSoftware::GetIntegerUnsigned( const char *data, int &num ) const
{
	bool ret = GetIntegerSigned( data, num );
	num = abs( num );
	return ret;
}

bool SimpleGPCSoftware::GetIntegerHex( const char *data, unsigned int &num ) const
{
	char* stmp = NULL;
	int itmp = strtol( data, &stmp, 16 );

	if ((strlen( data ) > 0) && (strlen( stmp ) == 0))
	{
		num = abs( itmp );
		return true;
	}
	else return false;
}

bool SimpleGPCSoftware::GetDoubleSigned( const char *data, double &num ) const
{
	char* stmp = NULL;
	double dtmp = strtod( data, &stmp );

	if ((strlen( data ) > 0) && (strlen( stmp ) == 0))
	{
		num = dtmp;
		return true;
	}
	else return false;
}

bool SimpleGPCSoftware::GetDoubleUnsigned( const char *data, double &num ) const
{
	bool ret = GetDoubleSigned( data, num );
	num = fabs( num );
	return ret;
}

void SimpleGPCSoftware::ReadILOADs( const std::map<std::string,std::string>& ILOADs )
{
	return;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, double& var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		var = std::stod( it->second );
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, int& var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		var = std::stoi( it->second );
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, unsigned short& var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		var = std::stoi( it->second );
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD(const std::string& name, const std::map<std::string, std::string>& ILOADs, unsigned short count, float* var)
{
	std::map<std::string, std::string>::const_iterator it = ILOADs.find(name);
	if (it != ILOADs.end())
	{
		unsigned short i = 0;
		float tmp;
		std::stringstream ss(it->second);
		while (ss >> tmp)
		{
			if (i >= count)
			{
				// log error
				oapiWriteLogV("(SSV_OV) [ERROR] I-LOAD with too many elements: %s", name.c_str());
				//throw std::exception( std::string( "I-LOAD with too many elements: " + name ).c_str() );
				return false;
			}
			var[i] = tmp;
			i++;
		}
		if (i != count)
		{
			// log error
			oapiWriteLogV("(SSV_OV) [ERROR] I-LOAD with too few elements: %s", name.c_str());
			//throw std::exception( std::string( "I-LOAD with too few elements: " + name ).c_str() );
			return false;
		}
		return true;
	}
	// log error
	oapiWriteLogV("(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str());
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, unsigned short count, double* var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		unsigned short i = 0;
		double tmp;
		std::stringstream ss( it->second );
		while (ss >> tmp)
		{
			if (i >= count)
			{
				// log error
				oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too many elements: %s", name.c_str() );
				//throw std::exception( std::string( "I-LOAD with too many elements: " + name ).c_str() );
				return false;
			}
			var[i] = tmp;
			i++;
		}
		if (i != count)
		{
			// log error
			oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too few elements: %s", name.c_str() );
			//throw std::exception( std::string( "I-LOAD with too few elements: " + name ).c_str() );
			return false;
		}
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, unsigned short count, int* var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		unsigned short i = 0;
		int tmp;
		std::stringstream ss( it->second );
		while (ss >> tmp)
		{
			if (i >= count)
			{
				// log error
				oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too many elements: %s", name.c_str() );
				//throw std::exception( std::string( "I-LOAD with too many elements: " + name ).c_str() );
				return false;
			}
			var[i] = tmp;
			i++;
		}
		if (i != count)
		{
			// log error
			oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too few elements: %s", name.c_str() );
			//throw std::exception( std::string( "I-LOAD with too few elements: " + name ).c_str() );
			return false;
		}
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::GetValILOAD( const std::string& name, const std::map<std::string,std::string>& ILOADs, unsigned short count, unsigned short* var )
{
	std::map<std::string,std::string>::const_iterator it = ILOADs.find( name );
	if (it != ILOADs.end())
	{
		unsigned short i = 0;
		unsigned short tmp;
		std::stringstream ss( it->second );
		while (ss >> tmp)
		{
			if (i >= count)
			{
				// log error
				oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too many elements: %s", name.c_str() );
				//throw std::exception( std::string( "I-LOAD with too many elements: " + name ).c_str() );
				return false;
			}
			var[i] = tmp;
			i++;
		}
		if (i != count)
		{
			// log error
			oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD with too few elements: %s", name.c_str() );
			//throw std::exception( std::string( "I-LOAD with too few elements: " + name ).c_str() );
			return false;
		}
		return true;
	}
	// log error
	oapiWriteLogV( "(SSV_OV) [ERROR] I-LOAD missing: %s", name.c_str() );
	//throw std::exception( std::string( "I-LOAD missing: " + name ).c_str() );
	return false;
}

bool SimpleGPCSoftware::FFCommfaulted( unsigned int n ) const
{
	static const unsigned int FF_BITS[4] = {COMMFAULT_FF1, COMMFAULT_FF2, COMMFAULT_FF3, COMMFAULT_FF4};
	if ((n < 1) || (n > 4)) return false;
	return (ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & FF_BITS[n - 1]) != 0;
}

bool SimpleGPCSoftware::DualChannel( bool a, bool b, unsigned int ffA, unsigned int ffB ) const
{
	const bool heardA = !FFCommfaulted( ffA );
	const bool heardB = !FFCommfaulted( ffB );
	if (heardA && heardB) return a && b;
	if (heardA) return a;
	if (heardB) return b;
	return false;
}

bool SimpleGPCSoftware::Vote( bool a, bool b, bool c, unsigned int ffA, unsigned int ffB, unsigned int ffC ) const
{
	const bool heardA = !FFCommfaulted( ffA );
	const bool heardB = !FFCommfaulted( ffB );
	const bool heardC = !FFCommfaulted( ffC );
	const int heard = (heardA ? 1 : 0) + (heardB ? 1 : 0) + (heardC ? 1 : 0);
	const int yes = ((heardA && a) ? 1 : 0) + ((heardB && b) ? 1 : 0) + ((heardC && c) ? 1 : 0);
	if (heard == 3) return yes >= 2;
	if (heard == 0) return false;
	return yes == heard;// two heard: both agree; one heard: that one
}

}
