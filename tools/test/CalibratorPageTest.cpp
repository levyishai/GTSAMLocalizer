#include "CalibratorPage.h"
#include "CommandDescriptions.h"
#include "CommandLine.h"
#include "Commands.h"
#include "HttpServer.h"
#include "ToolScenarios.h"

#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    constexpr const char *TOKEN = "test-token";

    HttpRequest createRequest(const std::string &method, const std::string &path, const std::string &body = "",
                              const std::map<std::string, std::string> &query = {}) {
        HttpRequest request;
        request.method = method;
        request.path = path;
        request.body = body;
        request.query = query;
        request.headers = {{"host", "127.0.0.1"}, {"x-calibrator-token", TOKEN}};
        return request;
    }

    nlohmann::json parse(const HttpResponse &response) {
        return nlohmann::json::parse(response.body);
    }

    /** Polls the job until it finishes, gathering its output. */
    nlohmann::json waitForJob(CalibratorPage &page, std::string &output) {
        page.waitForCommand();
        const nlohmann::json job = parse(page.handle(createRequest("GET", "/api/job", "", {{"since", "0"}})));
        for (const nlohmann::json &chunk : job.at("output"))
            output += chunk.at("text").get<std::string>();
        return job;
    }

    /** One HTTP exchange over a real socket, as a browser would make it. */
    std::string fetch(int port, const std::string &request) {
#if defined(_WIN32)
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
        const SOCKET socket = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#else
        const int socket = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#endif
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(static_cast<unsigned short>(port));
        std::string response;
        if (connect(socket, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0) {
            send(socket, request.data(), static_cast<int>(request.size()), 0);
            char buffer[4096];
            int count;
            while ((count = recv(socket, buffer, sizeof(buffer), 0)) > 0)
                response.append(buffer, static_cast<size_t>(count));
        }
#if defined(_WIN32)
        closesocket(socket);
#else
        close(socket);
#endif
        return response;
    }
}

TEST(CalibratorPageTest, theFormHasExactlyTheOptionsTheCommandLineTakes) {
    std::vector<Command> described;
    for (const CommandDescription &command : getCommandDescriptions()) {
        described.push_back(command.command);
        std::vector<std::string> names;
        for (const OptionDescription &option : command.options)
            names.push_back(option.name);
        std::sort(names.begin(), names.end());
        EXPECT_EQ(getOptionNames(command.command), names) << getCommandName(command.command);
        for (const OptionDescription &option : command.options)
            EXPECT_FALSE(option.help.empty()) << getCommandName(command.command) << " --" << option.name;
    }
    std::sort(described.begin(), described.end());
    EXPECT_EQ((std::vector<Command>{Command::ODOMETRY, Command::CAMERAS, Command::ROBOT, Command::TAGS, Command::ALL, Command::BENCHMARK,
                                    Command::INSPECT}), described);
}

TEST(CalibratorPageTest, onlyThePageOnThisComputerIsAnswered) {
    CalibratorPage page([](const std::vector<std::string> &) { return 0; }, TOKEN);
    page.setPort(5990);

    HttpRequest index = createRequest("GET", "/");
    index.headers["host"] = "127.0.0.1:5990";
    const HttpResponse served = page.handle(index);
    EXPECT_EQ(200, served.status);
    EXPECT_NE(std::string::npos, served.body.find(TOKEN)) << "the page carries its token";
    EXPECT_EQ(std::string::npos, served.body.find("__TOKEN__"));

    HttpRequest withoutToken = createRequest("GET", "/api/describe");
    withoutToken.headers["host"] = "localhost:5990";
    withoutToken.headers.erase("x-calibrator-token");
    EXPECT_EQ(403, page.handle(withoutToken).status) << "another website cannot read the token, so it cannot run a command";

    HttpRequest otherHost = createRequest("GET", "/api/describe");
    otherHost.headers["host"] = "attacker.example:5990";
    EXPECT_EQ(403, page.handle(otherHost).status) << "a name that resolves to this computer is refused";

    HttpRequest described = createRequest("GET", "/api/describe");
    described.headers["host"] = "127.0.0.1:5990";
    const HttpResponse description = page.handle(described);
    ASSERT_EQ(200, description.status);
    EXPECT_EQ(7u, parse(description).at("commands").size());
}

TEST(CalibratorPageTest, aCommandRunsWithItsOutputCaptured) {
    std::vector<std::string> received;
    CalibratorPage page([&](const std::vector<std::string> &arguments) {
        received = arguments;
        std::cout << "report line\n";
        std::cerr << "error: something\n";
        return 1;
    }, TOKEN);

    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    std::string output;
    const nlohmann::json job = waitForJob(page, output);

    EXPECT_EQ((std::vector<std::string>{"inspect", "a.batches"}), received);
    EXPECT_FALSE(job.at("isRunning").get<bool>());
    EXPECT_EQ(1, job.at("exitCode").get<int>());
    EXPECT_EQ("report line\nerror: something\n", output);
    EXPECT_TRUE(job.at("output").back().at("isError").get<bool>());
    // A later read gets only what came after it.
    const size_t next = job.at("next").get<size_t>();
    EXPECT_TRUE(parse(page.handle(createRequest("GET", "/api/job", "", {{"since", std::to_string(next)}}))).at("output").empty());
}

TEST(CalibratorPageTest, theRealCommandWritesItsResultsAndListsThem) {
    const simulator::ScenarioConfig scenario = createHomeScenario(20);
    const LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
    const std::string batchFile = writeBatchFile(createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "page"),
                                                 "page.batches");
    const std::filesystem::path outputFolder = std::filesystem::path(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) / "page-output";
    std::filesystem::remove_all(outputFolder);
    CalibratorPage page([](const std::vector<std::string> &arguments) { return runCommandLine(arguments); }, TOKEN);

    const nlohmann::json request = {{"arguments", {"cameras", batchFile, "--tag", std::to_string(HOME_TRUSTED_TAG_ID), "--output", outputFolder.string()}}};
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", request.dump())).status);
    std::string output;
    const nlohmann::json job = waitForJob(page, output);

    EXPECT_EQ(0, job.at("exitCode").get<int>()) << output;
    std::vector<std::string> names;
    for (const nlohmann::json &file : job.at("files"))
        names.push_back(std::filesystem::u8path(file.get<std::string>()).filename().string());
    EXPECT_EQ((std::vector<std::string>{"cameras-report.txt", "cameras.json"}), names);
    const nlohmann::json viewed = parse(page.handle(createRequest("GET", "/api/file", "", {{"path", job.at("files")[1].get<std::string>()}})));
    EXPECT_TRUE(nlohmann::json::accept(viewed.at("text").get<std::string>()));
}

TEST(CalibratorPageTest, aSecondCommandWaitsForTheFirst) {
    std::mutex gate;
    gate.lock();
    CalibratorPage page([&](const std::vector<std::string> &) {
        std::lock_guard<std::mutex> lock(gate);
        return 0;
    }, TOKEN);
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    EXPECT_EQ(409, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "b.batches"]})")).status);
    gate.unlock();
    page.waitForCommand();
    EXPECT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "b.batches"]})")).status);
}

TEST(CalibratorPageTest, theBrowserListsFoldersFirstThenFiles) {
    const std::filesystem::path folder = std::filesystem::path(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) / "page-browse";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder / "logs");
    std::ofstream(folder / "b.batches") << "x";
    std::ofstream(folder / "a.json") << "{}";
    CalibratorPage page([](const std::vector<std::string> &) { return 0; }, TOKEN);

    const nlohmann::json listing = parse(page.handle(createRequest("GET", "/api/browse", "", {{"path", folder.string()}})));
    std::vector<std::string> names;
    for (const nlohmann::json &entry : listing.at("entries"))
        names.push_back(entry.at("name").get<std::string>());
    EXPECT_EQ((std::vector<std::string>{"logs", "a.json", "b.batches"}), names);
    EXPECT_TRUE(listing.at("entries")[0].at("isDirectory").get<bool>());
    EXPECT_EQ(404, page.handle(createRequest("GET", "/api/browse", "", {{"path", (folder / "missing").string()}})).status);
}

TEST(CalibratorPageTest, theServerAnswersOverASocket) {
    CalibratorPage page([](const std::vector<std::string> &) { return 0; }, TOKEN);
    HttpServer server([&page](const HttpRequest &request) { return page.handle(request); });
    std::string errorMessage;
    ASSERT_TRUE(server.start(0, errorMessage)) << errorMessage;
    page.setPort(server.getPort());
    const std::string host = "127.0.0.1:" + std::to_string(server.getPort());

    const std::string index = fetch(server.getPort(), "GET / HTTP/1.1\r\nHost: " + host + "\r\n\r\n");
    EXPECT_EQ(0u, index.rfind("HTTP/1.1 200 OK", 0)) << index.substr(0, 200);
    EXPECT_NE(std::string::npos, index.find("<title>gtsamcalibrator</title>"));

    const std::string body = R"({"arguments": ["inspect", "x.batches"]})";
    const std::string run = fetch(server.getPort(), "POST /api/run HTTP/1.1\r\nHost: " + host + "\r\nX-Calibrator-Token: " + TOKEN +
                                                    "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body);
    EXPECT_EQ(0u, run.rfind("HTTP/1.1 200 OK", 0)) << run.substr(0, 200);
    page.waitForCommand();
    server.stop();
}

TEST(CalibratorPageTest, requestsAreReadWhole) {
    HttpRequest request;
    EXPECT_FALSE(HttpServer::parseRequest("GET / HTTP/1.1\r\nHost: x", request)) << "the headers are not over";
    EXPECT_FALSE(HttpServer::parseRequest("POST /a HTTP/1.1\r\nContent-Length: 5\r\n\r\nab", request)) << "the body is not over";
    ASSERT_TRUE(HttpServer::parseRequest("POST /api/file?path=C%3A%5Clogs%5Ca%20b.json&x=1 HTTP/1.1\r\nContent-Length: 2\r\n\r\nab", request));
    EXPECT_EQ("POST", request.method);
    EXPECT_EQ("/api/file", request.path);
    EXPECT_EQ("C:\\logs\\a b.json", request.query.at("path"));
    EXPECT_EQ("ab", request.body);
}
