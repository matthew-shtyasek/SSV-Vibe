/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external input of the keyboard of the DPS: the text commands that come in UDP datagrams (a Stream Deck, an Arduino with a bridge, a script), see Doc\SSV Keyboard API.md.

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Vessel is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Vessel; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _SSV_KEYBOARD_EXTERNAL_INPUT_H_
#define _SSV_KEYBOARD_EXTERNAL_INPUT_H_


#include <winsock2.h>
#include <string>
#include <vector>


namespace kbinput
{
	/** One datagram: the text of the command (without the line end) and who sent it (to answer). */
	struct Message
	{
		std::string text;
		sockaddr_in from;
	};

	/** A UDP socket that is read without waiting (from the main thread of Orbiter, when it has the time). */
	class UdpInput
	{
		public:
			UdpInput();
			~UdpInput();

			/** Starts to listen at an address (the text of an IPv4 address: "127.0.0.1" only the programs of this PC, "0.0.0.0" the network too) and a port. @return false if it does not work (the error is in `Error`) */
			bool Start( const std::string& address, int port );
			void Stop();
			bool IsListening() const {return socket_ != INVALID_SOCKET;}
			int Port() const {return port_;}
			const std::string& Error() const {return error_;}

			/** The datagrams that have come since the last call. */
			std::vector<Message> Poll();
			/** An answer to the sender of a datagram. */
			void Reply( const Message& to, const std::string& text );

		private:
			SOCKET socket_;
			int port_;
			bool wsaStarted_;
			std::string error_;
	};
}


#endif// _SSV_KEYBOARD_EXTERNAL_INPUT_H_
