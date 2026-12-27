#include "HttpServer.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <sstream>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace gtsamlocalizer::tools {
    namespace {
        /** A request larger than this is refused: the page only sends small JSON bodies. */
        constexpr size_t MAXIMUM_REQUEST_BYTES = 1 << 20;
        /** How long the server waits for a connection before checking whether it should stop, in milliseconds. */
        constexpr int ACCEPT_POLL_MILLISECONDS = 200;

#if defined(_WIN32)
        using Socket = SOCKET;
        const Socket INVALID = INVALID_SOCKET;

        void closeSocket(Socket socket) {
            closesocket(socket);
        }

        bool startSockets() {
            WSADATA data;
            return WSAStartup(MAKEWORD(2, 2), &data) == 0;
        }

        bool waitReadable(Socket socket, int milliseconds) {
            WSAPOLLFD descriptor{socket, POLLRDNORM, 0};
            return WSAPoll(&descriptor, 1, milliseconds) > 0;
        }
#else
        using Socket = int;
        const Socket INVALID = -1;

        void closeSocket(Socket socket) {
            close(socket);
        }

        bool startSockets() {
            return true;
        }

        bool waitReadable(Socket socket, int milliseconds) {
            pollfd descriptor{socket, POLLIN, 0};
            return poll(&descriptor, 1, milliseconds) > 0;
        }
#endif

        const char *getReason(int status) {
            switch (status) {
                case 200:
                    return "OK";
                case 400:
                    return "Bad Request";
                case 403:
                    return "Forbidden";
                case 404:
                    return "Not Found";
                case 409:
                    return "Conflict";
                case 413:
                    return "Payload Too Large";
                default:
                    return "Error";
            }
        }

        std::string toLower(std::string text) {
            std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return text;
        }

        std::string trim(const std::string &text) {
            const size_t first = text.find_first_not_of(" \t\r");
            if (first == std::string::npos)
                return "";
            return text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
        }

        void sendAll(Socket socket, const std::string &data) {
            size_t sent = 0;
            while (sent < data.size()) {
                const int count = send(socket, data.data() + sent, static_cast<int>(std::min<size_t>(data.size() - sent, 1 << 16)), 0);
                if (count <= 0)
                    return;
                sent += static_cast<size_t>(count);
            }
        }
    }

    HttpServer::HttpServer(Handler handler) : handler(std::move(handler)) {
    }

    HttpServer::~HttpServer() {
        stop();
    }

    bool HttpServer::start(int requestedPort, std::string &errorMessage) {
        if (!startSockets()) {
            errorMessage = "The network library could not be started";
            return false;
        }
        const Socket socket = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (socket == INVALID) {
            errorMessage = "No socket could be opened";
            return false;
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        // Only this computer can reach it.
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(static_cast<unsigned short>(requestedPort));
        if (bind(socket, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 || listen(socket, 16) != 0) {
            closeSocket(socket);
            errorMessage = "Port " + std::to_string(requestedPort) + " on 127.0.0.1 is not free";
            return false;
        }
        socklen_t length = sizeof(address);
        getsockname(socket, reinterpret_cast<sockaddr *>(&address), &length);
        port = ntohs(address.sin_port);
        listener = static_cast<std::intptr_t>(socket);
        isStopping = false;
        thread = std::thread([this] { serve(); });
        return true;
    }

    int HttpServer::getPort() const {
        return port;
    }

    void HttpServer::stop() {
        isStopping = true;
        if (thread.joinable())
            thread.join();
        if (listener != -1) {
            closeSocket(static_cast<Socket>(listener));
            listener = -1;
        }
    }

    void HttpServer::serve() {
        const Socket socket = static_cast<Socket>(listener);
        while (!isStopping) {
            if (!waitReadable(socket, ACCEPT_POLL_MILLISECONDS))
                continue;
            const Socket connection = accept(socket, nullptr, nullptr);
            if (connection == INVALID)
                continue;
            answer(static_cast<std::intptr_t>(connection));
            closeSocket(connection);
        }
    }

    void HttpServer::answer(std::intptr_t connectionHandle) {
        const Socket connection = static_cast<Socket>(connectionHandle);
        std::string text;
        char buffer[8192];
        HttpRequest request;
        HttpResponse response;
        bool isComplete = false;
        while (text.size() <= MAXIMUM_REQUEST_BYTES) {
            if (!waitReadable(connection, 5000))
                break;
            const int count = recv(connection, buffer, sizeof(buffer), 0);
            if (count <= 0)
                break;
            text.append(buffer, static_cast<size_t>(count));
            if (parseRequest(text, request)) {
                isComplete = true;
                break;
            }
        }
        if (!isComplete) {
            response.status = text.size() > MAXIMUM_REQUEST_BYTES ? 413 : 400;
            response.body = "{\"error\": \"The request could not be read\"}";
        } else {
            try {
                response = handler(request);
            } catch (const std::exception &exception) {
                response.status = 500;
                response.body = std::string("{\"error\": \"") + exception.what() + "\"}";
            }
        }
        std::ostringstream header;
        header << "HTTP/1.1 " << response.status << " " << getReason(response.status) << "\r\nContent-Type: " << response.contentType
               << "\r\nContent-Length: " << response.body.size() << "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff"
               << "\r\nConnection: close\r\n\r\n";
        sendAll(connection, header.str() + response.body);
    }

    bool HttpServer::parseRequest(const std::string &text, HttpRequest &request) {
        const size_t headerEnd = text.find("\r\n\r\n");
        if (headerEnd == std::string::npos)
            return false;
        std::istringstream lines(text.substr(0, headerEnd));
        std::string line;
        if (!std::getline(lines, line))
            return false;
        std::istringstream requestLine(trim(line));
        std::string target, version;
        requestLine >> request.method >> target >> version;
        if (request.method.empty() || target.empty())
            return false;
        request.headers.clear();
        while (std::getline(lines, line)) {
            const size_t colon = line.find(':');
            if (colon != std::string::npos)
                request.headers[toLower(trim(line.substr(0, colon)))] = trim(line.substr(colon + 1));
        }
        size_t bodyLength = 0;
        if (request.headers.count("content-length") > 0) {
            try {
                bodyLength = static_cast<size_t>(std::stoull(request.headers.at("content-length")));
            } catch (const std::exception &) {
                return false;
            }
        }
        if (text.size() < headerEnd + 4 + bodyLength)
            return false;
        request.body = text.substr(headerEnd + 4, bodyLength);

        const size_t questionMark = target.find('?');
        request.path = decodePercent(target.substr(0, questionMark));
        request.query.clear();
        if (questionMark != std::string::npos) {
            std::istringstream parameters(target.substr(questionMark + 1));
            std::string parameter;
            while (std::getline(parameters, parameter, '&')) {
                const size_t equals = parameter.find('=');
                request.query[decodePercent(parameter.substr(0, equals))] =
                        equals == std::string::npos ? "" : decodePercent(parameter.substr(equals + 1));
            }
        }
        return true;
    }

    std::string HttpServer::decodePercent(const std::string &text) {
        std::string decoded;
        decoded.reserve(text.size());
        for (size_t i = 0; i < text.size(); i++) {
            if (text[i] == '+') {
                decoded += ' ';
            } else if (text[i] == '%' && i + 2 < text.size() && std::isxdigit(static_cast<unsigned char>(text[i + 1])) &&
                       std::isxdigit(static_cast<unsigned char>(text[i + 2]))) {
                decoded += static_cast<char>(std::stoi(text.substr(i + 1, 2), nullptr, 16));
                i += 2;
            } else {
                decoded += text[i];
            }
        }
        return decoded;
    }
}
