#include "HttpClient.h"
#include "HttpServer.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <stdexcept>
#include <thread>

using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    using RequestState = HttpServer::RequestState;

    /** A server on any free port, answering with the handler. */
    class StartedServer {
    public:
        explicit StartedServer(HttpServer::Handler handler) : server(std::move(handler)) {
            std::string errorMessage;
            EXPECT_TRUE(server.start(0, errorMessage)) << errorMessage;
        }

        std::string get(const std::string &target) const {
            return fetch(server.getPort(), "GET " + target + " HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n");
        }

        HttpServer server;
    };

    HttpResponse answerOk(const HttpRequest &) {
        return HttpResponse{200, "text/plain; charset=utf-8", "ok"};
    }
}

TEST(HttpServerTest, requestsAreReadWhole) {
    HttpRequest request;
    EXPECT_EQ(RequestState::INCOMPLETE, HttpServer::parseRequest("GET / HTTP/1.1\r\nHost: x", request)) << "the headers are not over";
    EXPECT_EQ(RequestState::INCOMPLETE, HttpServer::parseRequest("POST /a HTTP/1.1\r\nContent-Length: 5\r\n\r\nab", request))
                        << "the body is not over";
    ASSERT_EQ(RequestState::COMPLETE,
              HttpServer::parseRequest("POST /api/file?path=C%3A%5Clogs%5Ca%20b.json&x=1 HTTP/1.1\r\nContent-Length: 2\r\n\r\nab", request));
    EXPECT_EQ("POST", request.method);
    EXPECT_EQ("/api/file", request.path);
    EXPECT_EQ("C:\\logs\\a b.json", request.query.at("path"));
    EXPECT_EQ("1", request.query.at("x"));
    EXPECT_EQ("ab", request.body);
    EXPECT_EQ(RequestState::INVALID, HttpServer::parseRequest("GET\r\n\r\n", request)) << "no target";
    EXPECT_EQ(RequestState::INVALID, HttpServer::parseRequest("GET http://other.example/ HTTP/1.1\r\n\r\n", request)) << "not a path";
}

TEST(HttpServerTest, aContentLengthIsDigitsWithinTheLimit) {
    HttpRequest request;
    const auto parseWithLength = [&](const std::string &length) {
        return HttpServer::parseRequest("POST /a HTTP/1.1\r\nContent-Length: " + length + "\r\n\r\nab", request);
    };
    EXPECT_EQ(RequestState::COMPLETE, parseWithLength("2"));
    EXPECT_EQ(RequestState::INVALID, parseWithLength("-1")) << "not read as a huge length";
    EXPECT_EQ(RequestState::INVALID, parseWithLength("2abc"));
    EXPECT_EQ(RequestState::INVALID, parseWithLength(""));
    EXPECT_EQ(RequestState::TOO_LARGE, parseWithLength("1048577")) << "one byte over the limit, refused before the body arrives";
    EXPECT_EQ(RequestState::TOO_LARGE, parseWithLength("99999999999999999999999999")) << "more than any integer holds";
}

TEST(HttpServerTest, aPlusIsASpaceInTheQueryOnly) {
    EXPECT_EQ("a+b c", HttpServer::decodePercent("a+b%20c"));
    EXPECT_EQ("A", HttpServer::decodePercent("%41"));
    EXPECT_EQ("%4", HttpServer::decodePercent("%4")) << "an unfinished escape stays as it is";
    EXPECT_EQ("%zz", HttpServer::decodePercent("%zz"));

    HttpRequest request;
    ASSERT_EQ(RequestState::COMPLETE, HttpServer::parseRequest("GET /a+b?name=c+d%2Be HTTP/1.1\r\n\r\n", request));
    EXPECT_EQ("/a+b", request.path);
    EXPECT_EQ("c d+e", request.query.at("name"));
}

TEST(HttpServerTest, aNullCharacterIsRefused) {
    HttpRequest request;
    EXPECT_EQ(RequestState::INVALID, HttpServer::parseRequest("GET /a%00b HTTP/1.1\r\n\r\n", request));
    EXPECT_EQ(RequestState::INVALID, HttpServer::parseRequest("GET /a?path=report.txt%00.json HTTP/1.1\r\n\r\n", request));
}

TEST(HttpServerTest, aRequestIsAnsweredWithTheServersPort) {
    const StartedServer started([](const HttpRequest &request) {
        return HttpResponse{200, "text/plain; charset=utf-8", request.path + " on " + std::to_string(request.serverPort)};
    });
    const std::string response = started.get("/some/path");
    EXPECT_EQ(0u, response.rfind("HTTP/1.1 200 OK\r\n", 0)) << response;
    EXPECT_EQ("/some/path on " + std::to_string(started.server.getPort()), getBody(response));
}

TEST(HttpServerTest, everyAnswerForbidsFramingCachingAndOtherSources) {
    const StartedServer started(answerOk);
    const std::string response = started.get("/");
    EXPECT_NE(std::string::npos, response.find("\r\nX-Frame-Options: DENY\r\n"));
    EXPECT_NE(std::string::npos, response.find("\r\nContent-Security-Policy: default-src 'none';"));
    EXPECT_NE(std::string::npos, response.find("frame-ancestors 'none'"));
    EXPECT_NE(std::string::npos, response.find("\r\nCache-Control: no-store\r\n"));
    EXPECT_NE(std::string::npos, response.find("\r\nX-Content-Type-Options: nosniff\r\n"));
    EXPECT_NE(std::string::npos, response.find("\r\nReferrer-Policy: no-referrer\r\n"));
}

TEST(HttpServerTest, aHandlersErrorIsAnsweredAsValidJson) {
    const std::string message = "Cannot open C:\\logs\\\"match 1\".batches";
    const StartedServer started([&](const HttpRequest &request) -> HttpResponse {
        if (request.path == "/exception")
            throw std::runtime_error(message);
        throw 1;
    });

    const std::string response = started.get("/exception");
    EXPECT_EQ(0u, response.rfind("HTTP/1.1 500 Internal Server Error\r\n", 0)) << response;
    const nlohmann::json body = nlohmann::json::parse(getBody(response), nullptr, false);
    ASSERT_FALSE(body.is_discarded()) << "backslashes and quotes are escaped: " << getBody(response);
    EXPECT_EQ(message, body.at("error").get<std::string>());

    const std::string other = started.get("/anything-else");
    EXPECT_EQ(0u, other.rfind("HTTP/1.1 500 ", 0)) << "what is not an exception is answered too, not left to end the process";
    EXPECT_TRUE(nlohmann::json::accept(getBody(other)));
}

TEST(HttpServerTest, requestsThatCannotBeReadAreRefused) {
    const StartedServer started(answerOk);
    const int port = started.server.getPort();
    EXPECT_EQ(0u, fetch(port, "POST /a HTTP/1.1\r\nContent-Length: 2000000\r\n\r\n").rfind("HTTP/1.1 413 ", 0))
                        << "refused from its length, without waiting for the body";
    const std::string invalid = fetch(port, "POST /a HTTP/1.1\r\nContent-Length: -1\r\n\r\n");
    EXPECT_EQ(0u, invalid.rfind("HTTP/1.1 400 ", 0));
    EXPECT_TRUE(nlohmann::json::accept(getBody(invalid)));
}

TEST(HttpServerTest, aSilentConnectionDoesNotHoldUpTheOthers) {
    const StartedServer started(answerOk);
    const HttpConnection silent(started.server.getPort());
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ("ok", getBody(started.get("/")));
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2)) << "answered while the silent connection is still open";
}

TEST(HttpServerTest, aConnectionClosedBeforeItsAnswerDoesNotEndTheServer) {
    // Large enough that the answer is still being sent when the connection closes, which raises SIGPIPE on Linux and macOS unless the
    // server asks for an error instead.
    const std::string largeBody(16 * 1024 * 1024, 'x');
    const StartedServer started([&](const HttpRequest &request) {
        if (request.path == "/large")
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return HttpResponse{200, "text/plain; charset=utf-8", request.path == "/large" ? largeBody : "ok"};
    });
    {
        const HttpConnection closedEarly(started.server.getPort());
        closedEarly.sendText("GET /large HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    EXPECT_EQ("ok", getBody(started.get("/")));
}

TEST(HttpServerTest, aPortInUseIsReported) {
    const StartedServer first(answerOk);
    HttpServer second(answerOk);
    std::string errorMessage;
    EXPECT_FALSE(second.start(first.server.getPort(), errorMessage));
    EXPECT_EQ("Port " + std::to_string(first.server.getPort()) + " on 127.0.0.1 is in use", errorMessage);
}

TEST(HttpServerTest, aPortIsUsedAgainRightAfterTheStop) {
    int port;
    {
        const StartedServer first(answerOk);
        port = first.server.getPort();
        EXPECT_EQ("ok", getBody(first.get("/"))) << "premise: the server closed a connection, which holds the port on Linux and macOS";
    }
    HttpServer second(answerOk);
    std::string errorMessage;
    EXPECT_TRUE(second.start(port, errorMessage)) << errorMessage;
}

TEST(HttpServerTest, aSilentConnectionDoesNotHoldUpTheStop) {
    StartedServer started(answerOk);
    const HttpConnection silent(started.server.getPort());
    EXPECT_EQ("ok", getBody(started.get("/"))) << "premise: the silent connection, which came first, is accepted";
    const auto start = std::chrono::steady_clock::now();
    started.server.stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));
}

TEST(HttpServerTest, nothingListensAfterTheStop) {
    HttpServer server(answerOk);
    std::string errorMessage;
    ASSERT_TRUE(server.start(0, errorMessage)) << errorMessage;
    const int port = server.getPort();
    EXPECT_EQ("ok", getBody(fetch(port, "GET / HTTP/1.1\r\n\r\n")));
    server.stop();
    EXPECT_EQ("", fetch(port, "GET / HTTP/1.1\r\n\r\n")) << "nothing listens after the stop";
}
