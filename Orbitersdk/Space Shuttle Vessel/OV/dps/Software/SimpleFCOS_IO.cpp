/******* SSV File Modification Notice *******
Date         Developer
2020/05/10   GLS
2020/06/20   GLS
2021/06/28   GLS
2021/08/24   GLS
2021/09/20   GLS
2021/10/23   GLS
2021/12/28   GLS
2021/12/29   GLS
2021/12/30   GLS
2022/01/29   GLS
2022/05/13   GLS
2022/05/19   GLS
2022/05/29   GLS
2022/06/04   GLS
2022/06/06   GLS
2022/06/10   GLS
2022/06/16   GLS
2022/06/23   GLS
2022/07/02   GLS
2022/08/05   GLS
2022/09/29   GLS
2022/10/09   GLS
2022/10/20   GLS
2022/10/25   GLS
2022/10/27   GLS
2022/11/15   GLS
2022/12/23   GLS
********************************************/
#include "SimpleFCOS_IO.h"
#include "../SimpleGPCSystem.h"


namespace dps
{
	constexpr unsigned short WordWrapPattern = 0b10110001110010;// HACK no clue of actual value, or if dynamic


	static void AnnounceIOError( SimpleGPCSystem* pGPC, const char* minorfield )
	{
		char cbuf[32];
		sprintf_s( cbuf, "    I/O ERROR  %s", minorfield );
		unsigned int j = pGPC->ReadCOMPOOL_IS( SCP_FAULT_IN_IDX );
		if (j < 5)
		{
			pGPC->WriteCOMPOOL_AC( SCP_FAULT_IN_MSG, j, cbuf, 5, 19 );
			pGPC->WriteCOMPOOL_AIS( SCP_FAULT_IN_CWCLASS, j, 3, 5 );
			pGPC->WriteCOMPOOL_IS( SCP_FAULT_IN_IDX, ++j );
		}
		return;
	}

	static void AnnounceMDMOutput( SimpleGPCSystem* pGPC, const char* minorfield )
	{
		char cbuf[32];
		sprintf_s( cbuf, "    MDM OUTPUT %s", minorfield );
		pGPC->PostFault( cbuf, 3 );
	}

	SimpleFCOS_IO::SimpleFCOS_IO( SimpleGPCSystem* _gpc )
	{
		pGPC = _gpc;
	}

	SimpleFCOS_IO::~SimpleFCOS_IO()
	{
	}

	void SimpleFCOS_IO::MDMReturnWord( unsigned short addr, unsigned short commfault_word, unsigned short commfault_counter, unsigned int commfault_word_mask, const char* minorfield )
	{
		SIMPLEBUS_COMMAND_WORD cw;

		pGPC->WriteBufferAddress = SCP_MDM_RETURN;
		pGPC->WriteBufferLength = 1;
		pGPC->SubSystemAddress = addr;
		cw.MIAaddr = pGPC->SubSystemAddress;
		cw.payload = (ModeControl_MDM_ReturnWord << 9) | (WordWrapPattern >> 5);
		cw.numwords = WordWrapPattern & 0b11111;
		pGPC->SimpleCOMPOOL[SCP_MDM_RETURN] = 0;
		pGPC->busCommand( cw, NULL );

		unsigned int counter = pGPC->ReadCOMPOOL_ID( commfault_counter );

		// check return: no answer at all is a strike, an answer with a wrong word is an MDM that has some problem inside (its data are good: no bypass, the crew is warned once)
		const unsigned short answer = pGPC->SimpleCOMPOOL[SCP_MDM_RETURN];
		const unsigned short expected = ((WordWrapPattern & 0b00111111111111) << 2);
		const unsigned int outputLatch = commfault_word_mask << COMMFAULT_OUTPUT_LATCH_SHIFT;
		if ((answer != 0) && (answer != expected))
		{
			counter &= ~commfault_word_mask;
			if ((counter & outputLatch) == 0)
			{
				counter |= outputLatch;
				AnnounceMDMOutput( pGPC, minorfield );
			}
			pGPC->WriteCOMPOOL_ID( commfault_counter, counter );
		}
		else if (answer != expected)
		{
			if ((counter & commfault_word_mask) != 0)
			{
				// 2º strike
				unsigned int cfw = pGPC->ReadCOMPOOL_ID( commfault_word );
				cfw |= commfault_word_mask;
				pGPC->WriteCOMPOOL_ID( commfault_word, cfw );
				AnnounceIOError( pGPC, minorfield );
			}
			else
			{
				// 1º strike
				counter |= commfault_word_mask;
				pGPC->WriteCOMPOOL_ID( commfault_counter, counter );
			}
		}
		else
		{
			// reset counter (the strike and the latch of MDM OUTPUT)
			counter &= ~(commfault_word_mask | outputLatch);
			pGPC->WriteCOMPOOL_ID( commfault_counter, counter );
		}
		return;
	}

	bool SimpleFCOS_IO::MDMFaulted( unsigned short commfault_word, unsigned int commfault_word_mask ) const
	{
		return (pGPC->ReadCOMPOOL_ID( commfault_word ) & commfault_word_mask) != 0;
	}

	bool SimpleFCOS_IO::MDMInService( unsigned short addr, unsigned short commfault_word, unsigned short commfault_counter, unsigned int commfault_word_mask, const char* minorfield )
	{
		if (!MDMFaulted( commfault_word, commfault_word_mask )) MDMReturnWord( addr, commfault_word, commfault_counter, commfault_word_mask, minorfield );
		return !MDMFaulted( commfault_word, commfault_word_mask );
	}

	void SimpleFCOS_IO::InputMDMDiscretes( unsigned short addr, unsigned short mode, unsigned short moduleaddr, unsigned short modulech, unsigned short memoryaddr )
	{
		SIMPLEBUS_COMMAND_WORD cw;

		pGPC->WriteBufferAddress = memoryaddr;
		pGPC->WriteBufferLength = 1;
		pGPC->SubSystemAddress = addr;
		cw.MIAaddr = pGPC->SubSystemAddress;
		cw.payload = (mode << 9) | (moduleaddr << 5) | modulech;
		cw.numwords = 0;
		pGPC->busCommand( cw, NULL );
		return;
	}

	void SimpleFCOS_IO::OutputMDMDiscretes( unsigned short addr, unsigned short mode, unsigned short moduleaddr, unsigned short modulech, unsigned short memoryaddr )
	{
		SIMPLEBUS_COMMAND_WORD cw;
		SIMPLEBUS_COMMANDDATA_WORD cdw[32];

		pGPC->SubSystemAddress = addr;
		pGPC->WriteBufferLength = 0;

		cw.MIAaddr = pGPC->SubSystemAddress;
		cw.payload = (mode << 9) | (moduleaddr << 5) | modulech;
		cw.numwords = 0;
		cdw[0].MIAaddr = pGPC->SubSystemAddress;
		cdw[0].payload = pGPC->SimpleCOMPOOL[memoryaddr];
		cdw[0].SEV = 0b101;
		pGPC->busCommand( cw, cdw );

		// reset memory location
		pGPC->SimpleCOMPOOL[memoryaddr] = 0;
		return;
	}

	void SimpleFCOS_IO::InputMDMAnalogs( unsigned short addr, unsigned short mode, unsigned short moduleaddr, unsigned short modulech, unsigned short memoryaddr )
	{
		SIMPLEBUS_COMMAND_WORD cw;

		pGPC->WriteBufferAddress = memoryaddr;
		pGPC->WriteBufferLength = 1;
		pGPC->SubSystemAddress = addr;
		cw.MIAaddr = pGPC->SubSystemAddress;
		cw.payload = (mode << 9) | (moduleaddr << 5) | modulech;
		cw.numwords = 0;
		pGPC->busCommand( cw, NULL );
		return;
	}

	void SimpleFCOS_IO::OutputMDMAnalogs( unsigned short addr, unsigned short mode, unsigned short moduleaddr, unsigned short modulech, unsigned short memoryaddr )
	{
		SIMPLEBUS_COMMAND_WORD cw;
		SIMPLEBUS_COMMANDDATA_WORD cdw[32];

		pGPC->SubSystemAddress = addr;
		pGPC->WriteBufferLength = 0;

		cw.MIAaddr = pGPC->SubSystemAddress;
		cw.payload = (mode << 9) | (moduleaddr << 5) | modulech;
		cw.numwords = 0;
		cdw[0].MIAaddr = pGPC->SubSystemAddress;
		cdw[0].payload = pGPC->SimpleCOMPOOL[memoryaddr];
		cdw[0].SEV = 0b101;
		pGPC->busCommand( cw, cdw );

		// reset memory location
		pGPC->SimpleCOMPOOL[memoryaddr] = 0;
		return;
	}

	void SimpleFCOS_IO::busRead( SIMPLEBUS_COMMANDDATA_WORD* cdw )
	{
		// save data from subsystem

		for (unsigned short i = 0; i < pGPC->WriteBufferLength; i++)
		{
			if (cdw[i].MIAaddr != pGPC->SubSystemAddress) return;// check if addr matches subsystem we're waiting data from
			pGPC->SimpleCOMPOOL[pGPC->WriteBufferAddress + i] = cdw[i].payload;
		}
		return;
	}
}
