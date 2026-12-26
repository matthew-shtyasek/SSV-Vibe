/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external input of the keyboard of the DPS: see ExternalInput.h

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
#include "ExternalInput.h"
#include <ws2tcpip.h>


namespace kbinput
{
	constexpr int MAX_DATAGRAM = 512;// a command is a line
	constexpr int MAX_PER_POLL = 64;// the datagrams that are taken in one call (the rest waits for the next one)

	UdpInput::UdpInput():socket_( INVALID_SOCKET ), port_( 0 ), wsaStarted_( false )
	{
	}

	UdpInput::~UdpInput()
	{
		Stop();
	}

	bool UdpInput::Start( const std::string& address, int port )
	{
		Stop();
		error_.clear();
		WSADATA data;
		if (WSAStartup( MAKEWORD( 2, 2 ), &data ) != 0)
		{
			error_ = "WSAStartup failed";
			return false;
		}
		wsaStarted_ = true;
		socket_ = socket( AF_INET, SOCK_DGRAM, IPPROTO_UDP );
		if (socket_ == INVALID_SOCKET)
		{
			error_ = "socket failed";
			Stop();
			return false;
		}
		sockaddr_in a = {};
		a.sin_family = AF_INET;
		a.sin_port = htons( static_cast<u_short>(port) );
		if (inet_pton( AF_INET, address.c_str(), &a.sin_addr ) != 1)
		{
			error_ = "not an IPv4 address: " + address;
			Stop();
			return false;
		}
		if (bind( socket_, reinterpret_cast<sockaddr*>(&a), sizeof( a ) ) != 0)
		{
			error_ = "the port " + std::to_string( port ) + " is in use";
			Stop();
			return false;
		}
		u_long nonBlocking = 1;
		ioctlsocket( socket_, FIONBIO, &nonBlocking );
		port_ = port;
		return true;
	}

	void UdpInput::Stop()
	{
		if (socket_ != INVALID_SOCKET)
		{
			closesocket( socket_ );
			socket_ = INVALID_SOCKET;
		}
		if (wsaStarted_)
		{
			WSACleanup();
			wsaStarted_ = false;
		}
		port_ = 0;
	}

	std::vector<Message> UdpInput::Poll()
	{
		std::vector<Message> out;
		if (socket_ == INVALID_SOCKET) return out;
		for (int n = 0; n < MAX_PER_POLL; n++)
		{
			char buf[MAX_DATAGRAM + 1];
			Message m = {};
			int fromLength = sizeof( m.from );
			const int got = recvfrom( socket_, buf, MAX_DATAGRAM, 0, reinterpret_cast<sockaddr*>(&m.from), &fromLength );
			if (got < 0) break;// nothing more (WSAEWOULDBLOCK) or an error of the socket
			buf[got] = 0;
			m.text = buf;
			while (!m.text.empty() && ((m.text.back() == '\n') || (m.text.back() == '\r') || (m.text.back() == 0))) m.text.pop_back();
			out.push_back( m );
		}
		return out;
	}

	void UdpInput::Reply( const Message& to, const std::string& text )
	{
		if (socket_ == INVALID_SOCKET) return;
		sendto( socket_, text.c_str(), static_cast<int>(text.size()), 0, reinterpret_cast<const sockaddr*>(&to.from), sizeof( to.from ) );
	}
}
