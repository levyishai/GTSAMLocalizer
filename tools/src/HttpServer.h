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
        /** The path without the query, such as /api/job. */
        std::string path;
        /** The query's parameters, percent-decoded. */
        std::map<std::string, std::string> query;
        /** Header names in lowercase. */
        std::map<std::string, std::string> headers;
        std::string body;
    };

    struct HttpResponse {
        int status = 200;
        std::string contentType = "application/json; charset=utf-8";
        std::string body;
    };

    /**
     * A small HTTP/1.1 server for one local user: it listens on 127.0.0.1 only, answers one request per connection, one connection at a
     * time, and closes it. Enough for a page in the user's own browser; nothing more is needed, so nothing more is built.
     */
    class HttpServer {
    public:
        using Handler = std::function<HttpResponse(const HttpRequest &)>;

        explicit HttpServer(Handler handler);

        ~HttpServer();

        HttpServer(const HttpServer &) = delete;

        HttpServer &operator=(const HttpServer &) = delete;

        /**
         * Starts listening, and answering on a thread of its own.
         *
         * @param port         the port, or 0 for any free one
         * @param errorMessage set to the reason when it cannot listen
         * @return whether it listens
         */
        bool start(int port, std::string &errorMessage);

        /** The port it listens on, once started. */
        int getPort() const;

        /** Stops listening and waits for the thread. */
        void stop();

        /** Reads one request from its text: the request line, the headers and a body of Content-Length bytes. */
        static bool parseRequest(const std::string &text, HttpRequest &request);

        static std::string decodePercent(const std::string &text);

    private:
        void serve();

        void answer(std::intptr_t connection);

        Handler handler;
        std::intptr_t listener = -1;
        int port = 0;
        std::atomic<bool> isStopping{false};
        std::thread thread;
    };
}
