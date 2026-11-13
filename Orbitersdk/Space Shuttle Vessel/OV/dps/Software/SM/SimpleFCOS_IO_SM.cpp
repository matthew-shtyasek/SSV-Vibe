#include "SimpleFCOS_IO_SM.h"
#include "../../SimpleGPCSystem.h"


namespace dps
{
	SimpleFCOS_IO_SM::SimpleFCOS_IO_SM( SimpleGPCSystem* _gpc ):SimpleFCOS_IO( _gpc )
	{
	}

	SimpleFCOS_IO_SM::~SimpleFCOS_IO_SM()
	{
	}

	void SimpleFCOS_IO_SM::input( void )
	{
		// send data requests to subystems
		switch (pGPC->GetMajorMode())
		{
			case 201:
			case 202:
				// MDM PF 1
				if (MDMInService( MDM_PF1_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_PF1, "PF1 " ))
				{
					InputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM3, ChannelAddress_0, SCP_PF1_IOM3_CH0_DATA );
					InputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_0, SCP_PF1_IOM6_CH0_DATA );
					InputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM9, ChannelAddress_0, SCP_PF1_IOM9_CH0_DATA );
				}

				// MDM PF 2
				if (MDMInService( MDM_PF2_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_PF2, "PF2 " ))
				{
					InputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM3, ChannelAddress_0, SCP_PF2_IOM3_CH0_DATA );
					InputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_0, SCP_PF2_IOM6_CH0_DATA );
					InputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM9, ChannelAddress_0, SCP_PF2_IOM9_CH0_DATA );
				}

				// HACK get OI data directly
				// MDM OF 1
				if (MDMInService( MDM_OF1_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OF1, "OF1 " ))
				{
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_0, SCP_OF1_IOM4_CH0_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_1, SCP_OF1_IOM4_CH1_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_2, SCP_OF1_IOM4_CH2_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_0, SCP_OF1_IOM6_CH0_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_1, SCP_OF1_IOM6_CH1_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_2, SCP_OF1_IOM6_CH2_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_0, SCP_OF1_IOM12_CH0_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_2, SCP_OF1_IOM12_CH2_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM14, ChannelAddress_0, SCP_OF1_IOM14_CH0_DATA );
					InputMDMDiscretes( MDM_OF1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM14, ChannelAddress_1, SCP_OF1_IOM14_CH1_DATA );
				}

				// MDM OF 2
				if (MDMInService( MDM_OF2_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OF2, "OF2 " ))
				{
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_0, SCP_OF2_IOM4_CH0_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_1, SCP_OF2_IOM4_CH1_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_2, SCP_OF2_IOM4_CH2_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_0, SCP_OF2_IOM6_CH0_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_1, SCP_OF2_IOM6_CH1_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_2, SCP_OF2_IOM6_CH2_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_1, SCP_OF2_IOM12_CH1_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_2, SCP_OF2_IOM12_CH2_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM14, ChannelAddress_0, SCP_OF2_IOM14_CH0_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM14, ChannelAddress_1, SCP_OF2_IOM14_CH1_DATA );
					InputMDMDiscretes( MDM_OF2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM14, ChannelAddress_2, SCP_OF2_IOM14_CH2_DATA );
				}

				// MDM OF 3
				if (MDMInService( MDM_OF3_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OF3, "OF3 " ))
				{
					InputMDMDiscretes( MDM_OF3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_0, SCP_OF3_IOM4_CH0_DATA );
					InputMDMDiscretes( MDM_OF3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM6, ChannelAddress_0, SCP_OF3_IOM6_CH0_DATA );
				}

				// MDM OF 4
				if (MDMInService( MDM_OF4_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OF4, "OF4 " ))
				{
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM2, ChannelAddress_1, SCP_OF4_IOM2_CH1_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM4, ChannelAddress_1, SCP_OF4_IOM4_CH1_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_2, SCP_OF4_IOM5_CH2_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM7, ChannelAddress_0, SCP_OF4_IOM7_CH0_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM7, ChannelAddress_2, SCP_OF4_IOM7_CH2_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM10, ChannelAddress_0, SCP_OF4_IOM10_CH0_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM10, ChannelAddress_1, SCP_OF4_IOM10_CH1_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM13, ChannelAddress_0, SCP_OF4_IOM13_CH0_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM13, ChannelAddress_1, SCP_OF4_IOM13_CH1_DATA );
					InputMDMDiscretes( MDM_OF4_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM15, ChannelAddress_0, SCP_OF4_IOM15_CH0_DATA );
				}

				// MDM OA 1
				if (MDMInService( MDM_OA1_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OA1, "OA1 " ))
				{
					InputMDMDiscretes( MDM_OA1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM1, ChannelAddress_1, SCP_OA1_IOM1_CH1_DATA );
					InputMDMDiscretes( MDM_OA1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_1, SCP_OA1_IOM5_CH1_DATA );
					InputMDMDiscretes( MDM_OA1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM7, ChannelAddress_1, SCP_OA1_IOM7_CH1_DATA );
					InputMDMDiscretes( MDM_OA1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM10, ChannelAddress_1, SCP_OA1_IOM10_CH1_DATA );
					InputMDMDiscretes( MDM_OA1_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_0, SCP_OA1_IOM12_CH0_DATA );
				}

				// MDM OA 2
				if (MDMInService( MDM_OA2_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OA2, "OA2 " ))
				{
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM1, ChannelAddress_1, SCP_OA2_IOM1_CH1_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM1, ChannelAddress_2, SCP_OA2_IOM1_CH2_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_0, SCP_OA2_IOM5_CH0_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_2, SCP_OA2_IOM5_CH2_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM7, ChannelAddress_2, SCP_OA2_IOM7_CH2_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM10, ChannelAddress_2, SCP_OA2_IOM10_CH2_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_0, SCP_OA2_IOM12_CH0_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_1, SCP_OA2_IOM12_CH1_DATA );
					InputMDMDiscretes( MDM_OA2_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_2, SCP_OA2_IOM12_CH2_DATA );
				}

				// MDM OA 3
				if (MDMInService( MDM_OA3_Address, SCP_COMMFAULT_WORD_2, SCP_COMMFAULT_WORD_COUNTER_2, COMMFAULT_OA3, "OA3 " ))
				{
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM1, ChannelAddress_1, SCP_OA3_IOM1_CH1_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM1, ChannelAddress_2, SCP_OA3_IOM1_CH2_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_0, SCP_OA3_IOM5_CH0_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM5, ChannelAddress_1, SCP_OA3_IOM5_CH1_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM7, ChannelAddress_2, SCP_OA3_IOM7_CH2_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM10, ChannelAddress_2, SCP_OA3_IOM10_CH2_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_0, SCP_OA3_IOM12_CH0_DATA );
					InputMDMDiscretes( MDM_OA3_Address, ModeControl_MDM_Transmit, ModuleAddress_IOM12, ChannelAddress_1, SCP_OA3_IOM12_CH1_DATA );
				}
				break;
		}
		return;
	}

	void SimpleFCOS_IO_SM::output( void )
	{
		// send commands to subystems
		switch (pGPC->GetMajorMode())// if OPS 2, let SM command PFs
		{
			case 201:
			case 202:
				// MDM PF 1
				if (!MDMFaulted( SCP_COMMFAULT_WORD_2, COMMFAULT_PF1 ))
				{
					OutputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Receive, ModuleAddress_IOM2, ChannelAddress_0, SCP_PF1_IOM2_CH0_DATA );
					OutputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Receive, ModuleAddress_IOM7, ChannelAddress_0, SCP_PF1_IOM7_CH0_DATA );
					OutputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Receive, ModuleAddress_IOM14, ChannelAddress_0, SCP_PF1_IOM14_CH0_DATA );
					OutputMDMDiscretes( MDM_PF1_Address, ModeControl_MDM_Receive, ModuleAddress_IOM14, ChannelAddress_2, SCP_PF1_IOM14_CH2_DATA );
				}

				// MDM PF 2
				if (!MDMFaulted( SCP_COMMFAULT_WORD_2, COMMFAULT_PF2 ))
				{
					OutputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Receive, ModuleAddress_IOM2, ChannelAddress_0, SCP_PF2_IOM2_CH0_DATA );
					OutputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Receive, ModuleAddress_IOM7, ChannelAddress_0, SCP_PF2_IOM7_CH0_DATA );
					OutputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Receive, ModuleAddress_IOM10, ChannelAddress_2, SCP_PF2_IOM10_CH2_DATA );
					OutputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Receive, ModuleAddress_IOM14, ChannelAddress_0, SCP_PF2_IOM14_CH0_DATA );
					OutputMDMDiscretes( MDM_PF2_Address, ModeControl_MDM_Receive, ModuleAddress_IOM14, ChannelAddress_2, SCP_PF2_IOM14_CH2_DATA );
				}
		}
		return;
	}
}
