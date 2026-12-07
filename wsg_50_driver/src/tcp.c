//======================================================================
/**
 *  @file
 *  tcp.c
 *
 *  @section tcp.c_general General file information
 *
 *  @brief
 *  
 *
 *  @author wolfer
 *  @date	08.07.2011
 *  
 *  
 *  @section tcp.c_copyright Copyright
 *  
 *  Copyright 2011 Weiss Robotics, D-71636 Ludwigsburg, Germany
 *  
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the and Weiss Robotics GmbH nor the names of its 
 *       contributors may be used to endorse or promote products derived from
 *	 this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 */
//======================================================================


//------------------------------------------------------------------------
// Includes
//------------------------------------------------------------------------

#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "wsg_50_driver/interface.h"
#include "wsg_50_driver/tcp.h"


//------------------------------------------------------------------------
// Macros
//------------------------------------------------------------------------

#define TCP_RCV_TIMEOUT_SEC					60

//------------------------------------------------------------------------
// Typedefs, enums, structs
//------------------------------------------------------------------------


//------------------------------------------------------------------------
// Global variables
//------------------------------------------------------------------------

const interface_t tcp =
{
	.name = "tcp",
	.open = &tcp_open,
	.close = &tcp_close,
	.read = &tcp_read,
	.write = &tcp_write
};

static tcp_conn_t conn;
static pthread_mutex_t comm_mutex = PTHREAD_MUTEX_INITIALIZER;



//------------------------------------------------------------------------
// Local function prototypes
//------------------------------------------------------------------------


//------------------------------------------------------------------------
// Unit Testing
//------------------------------------------------------------------------


//------------------------------------------------------------------------
// Function implementation
//------------------------------------------------------------------------

/**
 * Open TCP socket
 *
 * @param *params		Connection parameters
 *
 * @return 0 on success, else -1
 */

int tcp_open( const void *params )
{
	int res;
	tcp_params_t *tcp = (tcp_params_t *) params;

	conn.server = tcp->addr;

	conn.sock = socket( PF_INET, SOCK_STREAM, IPPROTO_TCP );
	if( conn.sock < 0 )
	{
		fprintf( stderr, "Cannot open TCP socket\n" );
		return -1;
	}

    memset( (char *) &conn.si_server, 0, sizeof(conn.si_server) );
    conn.si_server.sin_family = AF_INET;
    conn.si_server.sin_port = htons( tcp->port );
    conn.si_server.sin_addr.s_addr = tcp->addr;

	unsigned int val = 1024;
    setsockopt( conn.sock, SOL_SOCKET, SO_RCVBUF, (void *) &val, (socklen_t) sizeof( val ) );

    struct timeval timeout = { .tv_sec = TCP_RCV_TIMEOUT_SEC, .tv_usec = 0 };
    setsockopt( conn.sock, SOL_SOCKET, SO_RCVTIMEO, (void *) &timeout, (socklen_t) sizeof( struct timeval ) );

    res = connect( conn.sock, (struct sockaddr *) &conn.si_server, sizeof(conn.si_server) );
    if ( res < 0 ) return -1;

    return 0;
}


/**
 * Close TCP socket
 *
 * @return 0
 */

void tcp_close( void )
{
	close( conn.sock );
	conn.sock = 0;
}


/**
 * Read character from TCP socket
 *
 * @return Character read
 */

int tcp_read( unsigned char *buf, unsigned int len )
{
    int res;

    if ( conn.sock <= 0 || buf == NULL ) return -1;
    if ( len == 0 ) return 0;

	// Wait until data is available WITHOUT holding the communication mutex: holding it across a blocking
	// recv() made every send wait for the next incoming message, and deadlocked the sender whenever the
	// gripper sent nothing (e.g. no automatic updates). Send and receive stay serialized by the mutex.
	{
		struct pollfd pfd;
		pfd.fd = conn.sock;
		pfd.events = POLLIN;
		pfd.revents = 0;
		int pr;
		do pr = poll( &pfd, 1, TCP_RCV_TIMEOUT_SEC * 1000 ); while ( pr < 0 && errno == EINTR );
		if ( pr <= 0 ) res = -1;  // timeout / error: same handling as a failed recv() below
		else
		{
			pthread_mutex_lock(&comm_mutex);
			// Read desired number of bytes (at most what is available, as before)
			res = recv( conn.sock, buf, len, 0 );
			pthread_mutex_unlock(&comm_mutex);
		}
	}
	if ( res < 0 )
	{
		close( conn.sock );
		quit( "Failed to read data from TCP socket\n" );
	}

    return res;
}




/**
 * Write to TCP socket
 *
 * @param *buf		Pointer to buffer that holds data to be sent
 * @param len		Number of bytes to send
 *
 * @return 0 if successful, -1 on failure
 */

int tcp_write( unsigned char *buf, unsigned int len )
{
    int res;

	if ( conn.sock <= 0 ) return( -1 );

	// Wait for communication mutex
	pthread_mutex_lock(&comm_mutex);
	res = send( conn.sock, buf, len, 0 );
	// Release communication mutex
	pthread_mutex_unlock(&comm_mutex);
    if ( res >= 0 ) return( res );
    else
    {
    	fprintf( stderr, "Failed to send data using TCP socket\n" );
    	return -1;
    }
}


//------------------------------------------------------------------------
// Test implementation
//------------------------------------------------------------------------
