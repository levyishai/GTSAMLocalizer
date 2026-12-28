/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <thread>

namespace gtsamlocalizer::tools {
    struct HttpRequest {
        std::string method;
        /** The path without the query, such as /api/job, percent-decoded. */
        std::string path;
        /** The query's parameters, percent-decoded. */
        std::map<std::string, std::string> query;
        /** Header names in lowercase. */
        std::map<std::string, std::string> headers;
        std::string body;
        /** The port of the server that read the request. */
        int serverPort = 0;
    };

    struct HttpResponse {
        int status = 200;
        std::string contentType = "application/json; charset=utf-8";
        std::string body;
    };

    /**
     * A small HTTP/1.1 server for one local user: it listens on 127.0.0.1 only, answers one request per connection, each connection on
     * a thread of its own, and closes it. The handler is therefore called from several threads. Every answer forbids caching, framing
     * and loading anything from another server.
     */
    class HttpServer {
    public:
        using Handler = std::function<HttpResponse(const HttpRequest &)>;

        /** How far the text of a request has come. */
        enum class RequestState {
            /** More bytes are needed. */
            INCOMPLETE,
            COMPLETE,
            /** Not a request this server reads: answered with 400. */
            INVALID,
            /** Its body is declared larger than the server accepts: answered with 413. */
            TOO_LARGE
        };

        explicit HttpServer(Handler handler);

        ~HttpServer();

        HttpServer(const HttpServer &) = delete;

        HttpServer &operator=(const HttpServer &) = delete;

        /**
         * Starts listening, and answering on threads of its own.
         *
         * @param port         the port, or 0 for any free one
         * @param errorMessage set to the reason when it cannot listen
         * @return whether it listens
         */
        bool start(int port, std::string &errorMessage);

        /** The port it listens on, once started. */
        int getPort() const;

        /** Stops listening and waits for the connections being answered. */
        void stop();

        /**
         * Reads one request from its text: the request line, the headers and a body of Content-Length bytes.
         *
         * @param text    what has arrived so far
         * @param request filled when the request is complete, except for its serverPort
         */
        static RequestState parseRequest(const std::string &text, HttpRequest &request);

        /** Decodes each %XX of a path, or of a query's name or value. A plus sign stays one. */
        static std::string decodePercent(const std::string &text);

    private:
        void serve();

        void answer(std::intptr_t connection) const;

        Handler handler;
        std::intptr_t listener = -1;
        int port = 0;
        std::atomic<bool> isStopping{false};
        std::thread thread;
    };
}
