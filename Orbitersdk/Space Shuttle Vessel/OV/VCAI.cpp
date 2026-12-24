#include "VCAI.h"
#include "vc\vc_defs.h"
#include <algorithm>
#include <Orbitersdk.h>


VCAI::VCAI( VESSEL2* vessel ) : vessel( vessel )
{
	// Initialize commands
	struct Command declutter_hud_left =
	{
	    1,
	    {
		// click down
		{AID_F6_HUD, PANEL_MOUSE_LBDOWN, 0.111180, 0.583268, 0.0},
		{AID_F6_HUD, PANEL_MOUSE_LBUP, 0.111180, 0.583268, 0.2}
	    }
	};
	commands.push_back( declutter_hud_left );

	struct Command declutter_hud_right =
	{
	    2,
	    {
		// click down
		{AID_F8_HUD, PANEL_MOUSE_LBDOWN, 0.104207, 0.573408, 0.0},
		{AID_F8_HUD, PANEL_MOUSE_LBUP, 0.104207, 0.573408, 0.2}
	    }
	};
	commands.push_back( declutter_hud_right );


	return;
}

void VCAI::Command( const int command_id )
{
	// Check if command is already active
	if (isCommandActive( command_id ))
	{
		return;
	}

	// Find the command in our predefined commands
	auto cmd = std::find_if(
		commands.begin(), commands.end(),
		[command_id]( const struct Command& c )
		{
			return c.command_id == command_id;
		} );

	if (cmd == commands.end())
	{
		// Command not found
		return;
	}

	// Create active command instance
	ActiveCommand activeCmd;
	activeCmd.command = &(*cmd);
	activeCmd.timer = 0;
	activeCmd.current_action_index = 0;

	active_commands.push_back( activeCmd );
	active_command_ids[command_id] = true;
}

void VCAI::Run( const double delta_time )
{
	// Process each active command
	for (auto& active_cmd : active_commands)
	{
		// Accumulate time for this command
		active_cmd.timer += delta_time;

		// Execute any pending actions
		executePendingActions( active_cmd );
	}

	// Clean up completed commands
	removeCompletedCommands();

	return;
}

void VCAI::executePendingActions( ActiveCommand& active_cmd )
{
	// Process actions in order
	if (active_cmd.current_action_index >= active_cmd.command->actions.size()) return;
	const double batchTime = active_cmd.command->actions[active_cmd.current_action_index].time_offset;
	while (active_cmd.current_action_index < active_cmd.command->actions.size())
	{
		const auto& action = active_cmd.command->actions[active_cmd.current_action_index];

		// Check if action time has passed
		if (active_cmd.timer >= action.time_offset && action.time_offset == batchTime)
		{
			executeAction( action.id, action.event, action.x, action.y );
			active_cmd.current_action_index++;
		}
		else
		{
			// Actions are in order, so remaining actions haven't reached time yet
			break;
		}
	}
	return;
}

void VCAI::executeAction( int id, uint8_t event, double x, double y )
{
	// Call the clbkVCMouseEvent function in VESSEL2
	if (vessel)
	{
		VECTOR3 v = _V( x, y, 0 );
		vessel->clbkVCMouseEvent( id, event, v );
	}

	return;
}

bool VCAI::isCommandActive( const int command_id )
{
	return active_command_ids.find( command_id ) != active_command_ids.end();
}

void VCAI::removeCompletedCommands( void )
{
	// Remove commands that have completed all their actions
	active_commands.erase(
		std::remove_if( active_commands.begin(), active_commands.end(),
		[this](const ActiveCommand& cmd)
		{
			// Check if all actions have been executed
			return cmd.current_action_index >= cmd.command->actions.size();
		} ),
		active_commands.end() );

	// Update active command IDs map
	for (auto it = active_command_ids.begin(); it != active_command_ids.end();)
	{
		bool found = false;
		for (const auto& active_cmd : active_commands)
		{
			if (active_cmd.command->command_id == it->first)
			{
				found = true;
				break;
			}
		}
		if (!found)
		{
			it = active_command_ids.erase(it);
		}
		else
		{
			++it;
		}
	}
}
