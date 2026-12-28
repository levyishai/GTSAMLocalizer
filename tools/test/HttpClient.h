/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <string>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace gtsamlocalizer::tools::test {
    /** A connection to a server on this computer, as a browser would open it. */
    class HttpConnection {
    public:
        explicit HttpConnection(int port) {
#if defined(_WIN32)
            WSADATA data;
            WSAStartup(MAKEWORD(2, 2), &data);
#endif
            handle = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            address.sin_port = htons(static_cast<unsigned short>(port));
            isConnected = connect(handle, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0;
        }

        ~HttpConnection() {
#if defined(_WIN32)
            closesocket(handle);
#else
            close(handle);
#endif
        }

        HttpConnection(const HttpConnection &) = delete;

        HttpConnection &operator=(const HttpConnection &) = delete;

        void sendText(const std::string &text) const {
            if (isConnected)
                send(handle, text.data(), static_cast<int>(text.size()), 0);
        }

        /** Reads until the server closes the connection. */
        std::string readAll() const {
            std::string response;
            char buffer[4096];
            while (isConnected) {
                const auto count = recv(handle, buffer, sizeof(buffer), 0);
                if (count <= 0)
                    break;
                response.append(buffer, static_cast<size_t>(count));
            }
            return response;
        }

    private:
#if defined(_WIN32)
        SOCKET handle;
#else
        int handle;
#endif
        bool isConnected = false;
    };

    /** One HTTP exchange: the request's text out, the whole response back. */
    inline std::string fetch(int port, const std::string &request) {
        const HttpConnection connection(port);
        connection.sendText(request);
        return connection.readAll();
    }

    /** The part of a response after its headers. */
    inline std::string getBody(const std::string &response) {
        const size_t headerEnd = response.find("\r\n\r\n");
        return headerEnd == std::string::npos ? "" : response.substr(headerEnd + 4);
    }
}
