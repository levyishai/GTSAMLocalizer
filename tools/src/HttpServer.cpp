#include "HttpServer.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <future>
#include <optional>
#include <sstream>
#include <vector>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace gtsamlocalizer::tools {
    namespace {
        /** A request larger than this is refused: the page only sends small JSON bodies. */
        constexpr size_t MAXIMUM_REQUEST_BYTES = 1 << 20;
        /** How long the server waits for a connection, or for more of a request, before checking whether it should stop, in milliseconds. */
        constexpr int POLL_MILLISECONDS = 200;
        /** How long a whole request may take to arrive before its connection is closed. */
        constexpr std::chrono::milliseconds READ_TIME_LIMIT(5000);
        /** Connections beyond this many at once are closed unanswered: a browser opens a handful. */
        constexpr size_t MAXIMUM_OPEN_CONNECTIONS = 64;
        /**
         * What every answer may do in the browser: run the page's own inline script and style, and talk to this server. No other site
         * can show the page in a frame, and nothing is cached or sent on as a referrer, so the address with the page's token stays here.
         */
        constexpr const char *SECURITY_HEADERS =
                "Cache-Control: no-store\r\n"
                "X-Content-Type-Options: nosniff\r\n"
                "X-Frame-Options: DENY\r\n"
                "Referrer-Policy: no-referrer\r\n"
                "Content-Security-Policy: default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; "
                "frame-ancestors 'none'; base-uri 'none'; form-action 'none'\r\n";

#if defined(_WIN32)
        using Socket = SOCKET;
        const Socket INVALID = INVALID_SOCKET;
        constexpr int SEND_FLAGS = 0;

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

        void keepFromChildProcesses(Socket) {
            // Windows sockets are not inherited here: the programs the page starts are created without handle inheritance.
        }

        void keepClosedConnectionQuiet(Socket) {
        }

        void allowPortOfClosedConnections(Socket) {
            // Windows gives such a port again as it is; the option there would let another program share it.
        }

        bool isAddressInUse() {
            return WSAGetLastError() == WSAEADDRINUSE;
        }
#else
        using Socket = int;
        const Socket INVALID = -1;
#if defined(MSG_NOSIGNAL)
        /** Writing to a connection the browser has closed is an error to handle, not a SIGPIPE that ends the process. */
        constexpr int SEND_FLAGS = MSG_NOSIGNAL;
#else
        constexpr int SEND_FLAGS = 0;
#endif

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

        /** A program the page starts (the browser, the file manager) must not inherit the socket: it would keep the port taken. */
        void keepFromChildProcesses(Socket socket) {
            fcntl(socket, F_SETFD, FD_CLOEXEC);
        }

        /** macOS has no MSG_NOSIGNAL; the same is set on the socket. */
        void keepClosedConnectionQuiet([[maybe_unused]] Socket socket) {
#if defined(SO_NOSIGPIPE)
            const int enabled = 1;
            setsockopt(socket, SOL_SOCKET, SO_NOSIGPIPE, &enabled, sizeof(enabled));
#endif
        }

        /** A port stays taken for about a minute by the connections closed on it, unless the socket says it may be used again. */
        void allowPortOfClosedConnections(Socket socket) {
            const int enabled = 1;
            setsockopt(socket, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
        }

        bool isAddressInUse() {
            return errno == EADDRINUSE;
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
                case 500:
                    return "Internal Server Error";
                default:
                    return "Error";
            }
        }

        HttpResponse createErrorResponse(int status, const std::string &message) {
            HttpResponse response;
            response.status = status;
            // A message with bytes that are not UTF-8 is still sent, with those bytes replaced.
            response.body = nlohmann::json({{"error", message}}).dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
            return response;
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

        bool hasNullCharacter(const std::string &text) {
            return text.find('\0') != std::string::npos;
        }

        /** In a query, unlike in a path, a plus sign is a space. */
        std::string decodeQueryPart(std::string text) {
            std::replace(text.begin(), text.end(), '+', ' ');
            return HttpServer::decodePercent(text);
        }

        /**
         * @return the body's length from a Content-Length header of digits only, or nothing; a length of more digits than any accepted
         *         request has is returned as one past the limit
         */
        std::optional<size_t> parseContentLength(const std::string &text) {
            if (text.empty() || !std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isdigit(c) != 0; }))
                return std::nullopt;
            if (text.size() > std::to_string(MAXIMUM_REQUEST_BYTES).size())
                return MAXIMUM_REQUEST_BYTES + 1;
            return static_cast<size_t>(std::stoull(text));
        }

        void sendAll(Socket socket, const std::string &data) {
            size_t sent = 0;
            while (sent < data.size()) {
                const auto count = send(socket, data.data() + sent, static_cast<int>(std::min<size_t>(data.size() - sent, 1 << 16)), SEND_FLAGS);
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
        const Socket listeningSocket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listeningSocket == INVALID) {
            errorMessage = "No socket could be opened";
            return false;
        }
        keepFromChildProcesses(listeningSocket);
        allowPortOfClosedConnections(listeningSocket);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        // Only this computer can reach it.
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(static_cast<unsigned short>(requestedPort));
        if (bind(listeningSocket, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 || listen(listeningSocket, 16) != 0) {
            errorMessage = isAddressInUse() ? "Port " + std::to_string(requestedPort) + " on 127.0.0.1 is in use"
                                            : "Could not listen on 127.0.0.1, port " + std::to_string(requestedPort);
            closeSocket(listeningSocket);
            return false;
        }
        socklen_t length = sizeof(address);
        getsockname(listeningSocket, reinterpret_cast<sockaddr *>(&address), &length);
        port = ntohs(address.sin_port);
        listener = static_cast<std::intptr_t>(listeningSocket);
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
        const Socket listeningSocket = static_cast<Socket>(listener);
        // A browser opens connections ahead of need and leaves them silent, so one silent connection must not hold up the others.
        // Leaving this function waits for every connection still being answered.
        std::vector<std::future<void>> openConnections;
        while (!isStopping) {
            openConnections.erase(std::remove_if(openConnections.begin(), openConnections.end(), [](const std::future<void> &connection) {
                return connection.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
            }), openConnections.end());
            if (!waitReadable(listeningSocket, POLL_MILLISECONDS))
                continue;
            const Socket connection = accept(listeningSocket, nullptr, nullptr);
            if (connection == INVALID)
                continue;
            if (openConnections.size() >= MAXIMUM_OPEN_CONNECTIONS) {
                closeSocket(connection);
                continue;
            }
            keepFromChildProcesses(connection);
            keepClosedConnectionQuiet(connection);
            openConnections.push_back(std::async(std::launch::async, [this, connection] {
                answer(static_cast<std::intptr_t>(connection));
                closeSocket(connection);
            }));
        }
    }

    void HttpServer::answer(std::intptr_t connectionHandle) const {
        const Socket connection = static_cast<Socket>(connectionHandle);
        std::string text;
        char buffer[8192];
        HttpRequest request;
        RequestState state = RequestState::INCOMPLETE;
        const auto readDeadline = std::chrono::steady_clock::now() + READ_TIME_LIMIT;
        while (state == RequestState::INCOMPLETE && text.size() <= MAXIMUM_REQUEST_BYTES && !isStopping &&
               std::chrono::steady_clock::now() < readDeadline) {
            // Nothing has come yet, or a signal cut the wait short.
            if (!waitReadable(connection, POLL_MILLISECONDS))
                continue;
            const auto count = recv(connection, buffer, sizeof(buffer), 0);
            if (count <= 0)
                break;
            text.append(buffer, static_cast<size_t>(count));
            state = parseRequest(text, request);
        }
        if (text.empty())
            return;
        HttpResponse response;
        if (state == RequestState::TOO_LARGE || text.size() > MAXIMUM_REQUEST_BYTES) {
            response = createErrorResponse(413, "The request is too large");
        } else if (state != RequestState::COMPLETE) {
            response = createErrorResponse(400, "The request could not be read");
        } else {
            request.serverPort = port;
            try {
                response = handler(request);
            } catch (const std::exception &exception) {
                response = createErrorResponse(500, exception.what());
            } catch (...) {
                response = createErrorResponse(500, "The request failed");
            }
        }
        std::ostringstream header;
        header << "HTTP/1.1 " << response.status << " " << getReason(response.status) << "\r\nContent-Type: " << response.contentType
               << "\r\nContent-Length: " << response.body.size() << "\r\n" << SECURITY_HEADERS << "Connection: close\r\n\r\n";
        sendAll(connection, header.str() + response.body);
    }

    HttpServer::RequestState HttpServer::parseRequest(const std::string &text, HttpRequest &request) {
        const size_t headerEnd = text.find("\r\n\r\n");
        if (headerEnd == std::string::npos)
            return RequestState::INCOMPLETE;
        std::istringstream lines(text.substr(0, headerEnd));
        std::string line;
        std::getline(lines, line);
        std::istringstream requestLine(trim(line));
        std::string target, version;
        requestLine >> request.method >> target >> version;
        if (request.method.empty() || target.empty() || target.front() != '/')
            return RequestState::INVALID;
        request.headers.clear();
        while (std::getline(lines, line)) {
            const size_t colon = line.find(':');
            if (colon != std::string::npos)
                request.headers[toLower(trim(line.substr(0, colon)))] = trim(line.substr(colon + 1));
        }
        size_t bodyLength = 0;
        const auto contentLength = request.headers.find("content-length");
        if (contentLength != request.headers.end()) {
            const std::optional<size_t> length = parseContentLength(contentLength->second);
            if (!length.has_value())
                return RequestState::INVALID;
            if (length.value() > MAXIMUM_REQUEST_BYTES)
                return RequestState::TOO_LARGE;
            bodyLength = length.value();
        }
        const size_t bodyStart = headerEnd + 4;
        if (text.size() < bodyStart + bodyLength)
            return RequestState::INCOMPLETE;
        request.body = text.substr(bodyStart, bodyLength);

        const size_t questionMark = target.find('?');
        request.path = decodePercent(target.substr(0, questionMark));
        request.query.clear();
        if (questionMark != std::string::npos) {
            std::istringstream parameters(target.substr(questionMark + 1));
            std::string parameter;
            while (std::getline(parameters, parameter, '&')) {
                const size_t equals = parameter.find('=');
                request.query[decodeQueryPart(parameter.substr(0, equals))] =
                        equals == std::string::npos ? "" : decodeQueryPart(parameter.substr(equals + 1));
            }
        }
        // A decoded null character would cut a file path short of what was checked.
        const bool hasNullInQuery = std::any_of(request.query.begin(), request.query.end(), [](const auto &parameter) {
            return hasNullCharacter(parameter.first) || hasNullCharacter(parameter.second);
        });
        return hasNullCharacter(request.path) || hasNullInQuery ? RequestState::INVALID : RequestState::COMPLETE;
    }

    std::string HttpServer::decodePercent(const std::string &text) {
        std::string decoded;
        decoded.reserve(text.size());
        for (size_t i = 0; i < text.size(); i++) {
            if (text[i] == '%' && i + 2 < text.size() && std::isxdigit(static_cast<unsigned char>(text[i + 1])) &&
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
