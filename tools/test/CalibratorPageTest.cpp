#include "CalibratorPage.h"
#include "CommandDescriptions.h"
#include "CommandLine.h"
#include "Commands.h"
#include "HttpClient.h"
#include "HttpServer.h"
#include "LargeStack.h"
#include "TestOutput.h"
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
#include <stdexcept>

#if defined(_WIN32)
#include <windows.h>
#endif

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    constexpr const char *TOKEN = "test-token";
    constexpr int PORT = 5990;

    /** A request as the page sends it: to this computer, with the token. */
    HttpRequest createRequest(const std::string &method, const std::string &path, const std::string &body = "",
                              const std::map<std::string, std::string> &query = {}) {
        HttpRequest request;
        request.method = method;
        request.path = path;
        request.body = body;
        request.query = query;
        request.serverPort = PORT;
        request.headers = {{"host", "127.0.0.1:" + std::to_string(PORT)}, {"x-calibrator-token", TOKEN}};
        return request;
    }

    int runNothing(const std::vector<std::string> &, std::vector<std::string> &) {
        return 0;
    }

    nlohmann::json parse(const HttpResponse &response) {
        return nlohmann::json::parse(response.body);
    }

    /** Waits for the job to finish, and gathers its output. */
    nlohmann::json waitForJob(CalibratorPage &page, std::string &output) {
        page.waitForCommand();
        const nlohmann::json job = parse(page.handle(createRequest("GET", "/api/job", "", {{"since", "0"}})));
        for (const nlohmann::json &chunk : job.at("output"))
            output += chunk.at("text").get<std::string>();
        return job;
    }

    int getStatus(CalibratorPage &page, const HttpRequest &request) {
        const HttpResponse response = page.handle(request);
        if (response.contentType.rfind("application/json", 0) == 0)
            EXPECT_TRUE(nlohmann::json::accept(response.body)) << response.body;
        return response.status;
    }

    /** An empty folder of this name in the test output folder. */
    std::filesystem::path createEmptyFolder(const std::string &name) {
        const std::filesystem::path folder = std::filesystem::path(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) / name;
        std::filesystem::remove_all(folder);
        std::filesystem::create_directories(folder);
        return folder;
    }
}

TEST(CalibratorPageTest, theFormHasExactlyTheOptionsTheCommandLineTakes) {
    std::vector<Command> described;
    for (const CommandDescription &command : getCommandDescriptions()) {
        described.push_back(command.command);
        std::vector<std::string> names;
        for (const OptionDescription &option : command.options) {
            names.push_back(option.name);
            const std::string name = getCommandName(command.command) + " --" + option.name;
            EXPECT_FALSE(option.help.empty()) << name;
            EXPECT_EQ(doesOptionTakeValue(option.name), option.kind != OptionKind::FLAG) << name;
            EXPECT_EQ(option.kind == OptionKind::CHOICE, !option.choices.empty()) << name;
        }
        std::sort(names.begin(), names.end());
        EXPECT_EQ(getOptionNames(command.command), names) << getCommandName(command.command);
    }
    // Every command the command line takes, so one that is added there cannot be left out of the page.
    std::vector<Command> taken = getCommands();
    std::sort(taken.begin(), taken.end());
    std::sort(described.begin(), described.end());
    EXPECT_EQ(taken, described);
}

TEST(CalibratorPageTest, theDescriptionSaysWhichOptionsRepeat) {
    CalibratorPage page(runNothing, TOKEN);
    const HttpResponse response = page.handle(createRequest("GET", "/api/describe"));
    ASSERT_EQ(200, response.status);
    const nlohmann::json commands = parse(response).at("commands");
    EXPECT_EQ(getCommands().size(), commands.size());
    for (const nlohmann::json &command : commands) {
        for (const nlohmann::json &option : command.at("options")) {
            const std::string name = option.at("name").get<std::string>();
            const bool isRepeatable = name == "apply" || (name == "priors" && command.at("name") == "benchmark");
            EXPECT_EQ(isRepeatable, option.at("repeatable").get<bool>()) << command.at("name") << " --" << name;
        }
    }
}

TEST(CalibratorPageTest, thePageIsServedOnlyAtTheAddressWithItsToken) {
    CalibratorPage page(runNothing, TOKEN);
    EXPECT_EQ("/?token=test-token", page.getAddressPath());

    const HttpResponse served = page.handle(createRequest("GET", "/", "", {{"token", TOKEN}}));
    EXPECT_EQ(200, served.status);
    EXPECT_NE(std::string::npos, served.body.find("<title>gtsamcalibrator</title>"));
    EXPECT_EQ(std::string::npos, served.body.find(TOKEN)) << "the token is in the address only, never in what is served";

    EXPECT_EQ(403, getStatus(page, createRequest("GET", "/"))) << "another program or user on the computer does not get the page";
    EXPECT_EQ(403, getStatus(page, createRequest("GET", "/", "", {{"token", "another-token"}})));
    EXPECT_EQ(403, getStatus(page, createRequest("GET", "/", "", {{"token", ""}})));
    EXPECT_EQ(403, getStatus(page, createRequest("POST", "/", "", {{"token", TOKEN}})));
    EXPECT_EQ(404, getStatus(page, createRequest("GET", "/index.html", "", {{"token", TOKEN}})));
}

TEST(CalibratorPageTest, onlyThePageOnThisComputerIsAnswered) {
    CalibratorPage page(runNothing, TOKEN);
    EXPECT_EQ(200, getStatus(page, createRequest("GET", "/api/describe")));

    HttpRequest withoutToken = createRequest("GET", "/api/describe");
    withoutToken.headers.erase("x-calibrator-token");
    EXPECT_EQ(403, getStatus(page, withoutToken)) << "another website cannot set the header, so it cannot run a command";
    HttpRequest wrongToken = createRequest("GET", "/api/describe");
    wrongToken.headers["x-calibrator-token"] = "another-token";
    EXPECT_EQ(403, getStatus(page, wrongToken));
    HttpRequest tokenInQuery = createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})", {{"token", TOKEN}});
    tokenInQuery.headers.erase("x-calibrator-token");
    EXPECT_EQ(403, getStatus(page, tokenInQuery)) << "a link another website makes can carry a query, so the query does not count here";

    HttpRequest otherHost = createRequest("GET", "/api/describe");
    otherHost.headers["host"] = "attacker.example:" + std::to_string(PORT);
    EXPECT_EQ(403, getStatus(page, otherHost)) << "a name that resolves to this computer is refused";
    HttpRequest otherPort = createRequest("GET", "/api/describe");
    otherPort.headers["host"] = "127.0.0.1:5991";
    EXPECT_EQ(403, getStatus(page, otherPort));
    HttpRequest withoutHost = createRequest("GET", "/api/describe");
    withoutHost.headers.erase("host");
    EXPECT_EQ(403, getStatus(page, withoutHost));

    HttpRequest byName = createRequest("GET", "/api/describe");
    byName.headers["host"] = "localhost:" + std::to_string(PORT);
    EXPECT_EQ(200, getStatus(page, byName));
    HttpRequest withoutPort = createRequest("GET", "/api/describe");
    withoutPort.headers["host"] = "127.0.0.1";
    EXPECT_EQ(403, getStatus(page, withoutPort));
    withoutPort.serverPort = 80;
    EXPECT_EQ(200, getStatus(page, withoutPort)) << "a browser leaves port 80 out of the Host";
}

TEST(CalibratorPageTest, aCommandRunsWithItsOutputCaptured) {
    std::vector<std::string> received;
    CalibratorPage page([&](const std::vector<std::string> &arguments, std::vector<std::string> &) {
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

TEST(CalibratorPageTest, aCommandThatThrowsEndsWithAnErrorAndTheOutputRestored) {
    std::streambuf *const standardOutput = std::cout.rdbuf();
    std::streambuf *const standardError = std::cerr.rdbuf();
    CalibratorPage page([](const std::vector<std::string> &, std::vector<std::string> &) -> int {
        throw std::runtime_error("the disk is \"full\"");
    }, TOKEN);

    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    std::string output;
    const nlohmann::json job = waitForJob(page, output);

    EXPECT_FALSE(job.at("isRunning").get<bool>());
    EXPECT_EQ(3, job.at("exitCode").get<int>());
    EXPECT_EQ("error: the command stopped on an unexpected problem: the disk is \"full\"\n", output);
    EXPECT_EQ(standardOutput, std::cout.rdbuf());
    EXPECT_EQ(standardError, std::cerr.rdbuf());
    EXPECT_EQ(200, getStatus(page, createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})"))) << "the next one runs";
}

TEST(CalibratorPageTest, theRealCommandWritesItsResultsAndListsThem) {
    const simulator::ScenarioConfig scenario = createHomeScenario(20);
    const LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
    const std::string batchFile = writeBatchFile(createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "page"),
                                                 "page.batches");
    const std::filesystem::path outputFolder = std::filesystem::path(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) / "page-output";
    std::filesystem::remove_all(outputFolder);
    CalibratorPage page(runCommandLine, TOKEN);

    const nlohmann::json request = {{"arguments", {"cameras", batchFile, "--tag", std::to_string(HOME_TRUSTED_TAG_ID), "--output", outputFolder.string()}}};
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", request.dump())).status);
    std::string output;
    const nlohmann::json job = waitForJob(page, output);

    EXPECT_EQ(0, job.at("exitCode").get<int>()) << output;
    std::vector<std::string> names;
    for (const nlohmann::json &file : job.at("files")) {
        const std::filesystem::path path = std::filesystem::u8path(file.get<std::string>());
        EXPECT_TRUE(path.is_absolute()) << path;
        names.push_back(path.filename().string());
    }
    EXPECT_EQ((std::vector<std::string>{"cameras-report.txt", "cameras.json"}), names);
    const nlohmann::json viewed = parse(page.handle(createRequest("GET", "/api/file", "", {{"path", job.at("files")[1].get<std::string>()}})));
    const nlohmann::json result = nlohmann::json::parse(viewed.at("text").get<std::string>(), nullptr, false);
    ASSERT_FALSE(result.is_discarded());
    EXPECT_EQ(403, getStatus(page, createRequest("GET", "/api/file", "", {{"path", batchFile}}))) << "a file the command read, not wrote";

    // What the page's copy buttons give: each camera's mount, with its time offset when the log was enough to find it, as the report prints
    // them.
    const nlohmann::json &robotCode = result.at("robotCode");
    ASSERT_EQ(robotConfig.cameras.size(), robotCode.size()) << output;
    for (size_t i = 0; i < robotCode.size(); i++) {
        const nlohmann::json &lines = robotCode[i], &camera = result.at("cameras")[i];
        const std::string code = lines.at("code").get<std::string>();
        EXPECT_EQ("camera " + std::to_string(camera.at("id").get<int>()), lines.at("name").get<std::string>());
        EXPECT_NE(std::string::npos, code.find("cameraConfig.robotToCamera = new Transform3d(")) << code;
        EXPECT_EQ(camera.at("timeOffsetSeconds").at("estimated").get<bool>(), code.find("cameraConfig.timeOffsetSeconds = ") != std::string::npos) << code;
        EXPECT_NE(std::string::npos, output.find(code)) << "the report has the same lines";
        EXPECT_EQ(lines.at("confirmed").get<bool>(), lines.at("unconfirmedReason").get<std::string>().empty());
    }
}

/**
 * The learned tags are written as a field layout. The library's own map is for a localizer that goes on learning, so it is written only when
 * asked for.
 */
TEST(CalibratorPageTest, theMapIsWrittenOnlyWhenAskedFor) {
    const simulator::ScenarioConfig scenario = createFieldScenario(20);
    const LocalizerConfig robotConfig = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    const std::string batchFile = writeBatchFile(createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "field"),
                                                 "field.batches");
    const auto runTags = [&](const std::vector<std::string> &options) {
        const std::filesystem::path outputFolder = createEmptyFolder("page-map");
        std::vector<std::string> arguments = {"tags", batchFile, "--output", outputFolder.string()};
        arguments.insert(arguments.end(), options.begin(), options.end());
        std::vector<std::string> writtenFiles;
        EXPECT_EQ(0, runOnLargeStack([&] { return runCommandLine(arguments, writtenFiles); }));
        std::vector<std::string> names;
        for (const std::filesystem::directory_entry &file : std::filesystem::directory_iterator(outputFolder))
            names.push_back(file.path().filename().string());
        std::sort(names.begin(), names.end());
        EXPECT_EQ(names.size(), writtenFiles.size());
        return names;
    };

    EXPECT_EQ((std::vector<std::string>{"layout.json", "tags-report.txt", "tags.json"}), runTags({}));
    EXPECT_EQ((std::vector<std::string>{"layout.json", "map.txt", "tags-report.txt", "tags.json"}), runTags({"--map"}));
}

TEST(CalibratorPageTest, onlyTheFilesTheLastCommandWroteAreShownAndRevealed) {
    const std::filesystem::path folder = createEmptyFolder("page-files");
    const std::string report = (folder / "report.txt").string(), large = (folder / "large.txt").string(),
            removed = (folder / "removed.txt").string(), other = (folder / "other.txt").string();
    std::ofstream(other) << "not a result";
    CalibratorPage page([&](const std::vector<std::string> &, std::vector<std::string> &writtenFiles) {
        std::ofstream(report) << "the report";
        std::ofstream(large) << std::string(9 * 1024 * 1024, 'x');
        writtenFiles = {report, large, removed};
        return 0;
    }, TOKEN);
    const auto view = [&](const std::string &path) { return page.handle(createRequest("GET", "/api/file", "", {{"path", path}})); };
    const auto reveal = [&](const std::string &path) {
        return getStatus(page, createRequest("POST", "/api/reveal", nlohmann::json({{"path", path}}).dump()));
    };

    EXPECT_EQ(403, view(other).status) << "nothing is shown before a command has written it";
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    page.waitForCommand();

    EXPECT_EQ("the report", parse(view(report)).at("text").get<std::string>());
    EXPECT_EQ(413, view(large).status);
    EXPECT_EQ(404, view(removed).status);
    EXPECT_EQ(400, getStatus(page, createRequest("GET", "/api/file")));
    for (const std::string &path : {other, (folder / "..\\page-files\\large.txt").string(), std::string("/etc/passwd"),
                                    std::string("C:\\Windows\\win.ini")}) {
        const HttpResponse refused = view(path);
        EXPECT_EQ(403, refused.status) << path;
        EXPECT_EQ(path + " is not a file the last command wrote", parse(refused).at("error").get<std::string>());
        EXPECT_EQ(403, reveal(path)) << path;
    }
    EXPECT_EQ(404, reveal(removed));
    EXPECT_EQ(400, getStatus(page, createRequest("POST", "/api/reveal", "{}")));
}

TEST(CalibratorPageTest, aFileThatCannotBeOpenedIsAnErrorAndNotAnEmptyFile) {
    const std::filesystem::path report = createEmptyFolder("page-locked-file") / "report.txt";
    CalibratorPage page([&](const std::vector<std::string> &, std::vector<std::string> &writtenFiles) {
        std::ofstream(report) << "the report";
        writtenFiles = {report.string()};
        return 0;
    }, TOKEN);
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    page.waitForCommand();
#if defined(_WIN32)
    // Open in another program that shares it with none.
    const HANDLE file = CreateFileW(report.c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    ASSERT_NE(INVALID_HANDLE_VALUE, file);
#else
    std::filesystem::permissions(report, std::filesystem::perms::none);
    if (std::ifstream(report))
        GTEST_SKIP() << "this user may read every file";
#endif

    EXPECT_EQ(500, getStatus(page, createRequest("GET", "/api/file", "", {{"path", report.string()}})));

#if defined(_WIN32)
    CloseHandle(file);
#else
    std::filesystem::permissions(report, std::filesystem::perms::owner_all);
#endif
}

TEST(CalibratorPageTest, aSecondCommandIsRefusedWhileTheFirstRuns) {
    std::mutex gate;
    gate.lock();
    CalibratorPage page([&](const std::vector<std::string> &, std::vector<std::string> &) {
        std::lock_guard<std::mutex> lock(gate);
        return 0;
    }, TOKEN);
    ASSERT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "a.batches"]})")).status);
    EXPECT_EQ(409, getStatus(page, createRequest("POST", "/api/run", R"({"arguments": ["inspect", "b.batches"]})")));
    EXPECT_TRUE(parse(page.handle(createRequest("GET", "/api/job"))).at("isRunning").get<bool>());
    gate.unlock();
    page.waitForCommand();
    EXPECT_EQ(200, page.handle(createRequest("POST", "/api/run", R"({"arguments": ["inspect", "b.batches"]})")).status);
}

TEST(CalibratorPageTest, requestsThatMakeNoSenseAreRefused) {
    CalibratorPage page(runNothing, TOKEN);
    EXPECT_EQ(400, getStatus(page, createRequest("POST", "/api/run", "not JSON")));
    EXPECT_EQ(400, getStatus(page, createRequest("POST", "/api/run", R"({"arguments": []})")));
    EXPECT_EQ(400, getStatus(page, createRequest("POST", "/api/run", R"({"arguments": "inspect a.batches"})")));
    EXPECT_EQ(400, getStatus(page, createRequest("POST", "/api/run", R"({"command": ["inspect"]})")));
    EXPECT_EQ(400, getStatus(page, createRequest("GET", "/api/job", "", {{"since", "soon"}})));
    EXPECT_EQ(400, getStatus(page, createRequest("GET", "/api/job", "", {{"since", "-1"}})));
    EXPECT_EQ(404, getStatus(page, createRequest("GET", "/api/run")));
    EXPECT_EQ(404, getStatus(page, createRequest("GET", "/api/unknown")));
    EXPECT_EQ(404, getStatus(page, createRequest("GET", "/favicon.ico")));
}

TEST(CalibratorPageTest, theBrowserListsFoldersFirstThenFiles) {
    const std::filesystem::path folder = createEmptyFolder("page-browse");
    std::filesystem::create_directories(folder / "logs");
    std::ofstream(folder / "b.batches") << "x";
    std::ofstream(folder / "a.json") << "{}";
    CalibratorPage page(runNothing, TOKEN);

    const nlohmann::json listing = parse(page.handle(createRequest("GET", "/api/browse", "", {{"path", folder.string()}})));
    std::vector<std::string> names;
    for (const nlohmann::json &entry : listing.at("entries"))
        names.push_back(entry.at("name").get<std::string>());
    EXPECT_EQ((std::vector<std::string>{"logs", "a.json", "b.batches"}), names);
    EXPECT_TRUE(listing.at("entries")[0].at("isDirectory").get<bool>());
    EXPECT_TRUE(std::filesystem::equivalent(folder.parent_path(), std::filesystem::u8path(listing.at("parent").get<std::string>())));
    EXPECT_EQ(404, getStatus(page, createRequest("GET", "/api/browse", "", {{"path", (folder / "missing").string()}})));
}

#if defined(_WIN32)
/** A folder as the root of a drive of its own, while it lives. */
class SubstitutedDrive {
public:
    explicit SubstitutedDrive(const std::filesystem::path &folder) : folder(folder) {
        for (wchar_t letter = L'Z'; letter > L'C' && name.empty(); letter--)
            if ((GetLogicalDrives() >> (letter - L'A') & 1) == 0 && DefineDosDeviceW(0, std::wstring{letter, L':'}.c_str(), folder.c_str()))
                name = {letter, L':'};
    }

    ~SubstitutedDrive() {
        DefineDosDeviceW(DDD_REMOVE_DEFINITION | DDD_EXACT_MATCH_ON_REMOVE, name.c_str(), folder.c_str());
    }

    std::string getRoot() const {
        return std::filesystem::path(name + L"\\").string();
    }

private:
    std::filesystem::path folder;
    std::wstring name;
};

/** A drive's root has no folder above it, so it lists the other drives: Up alone would never reach a USB stick. */
TEST(CalibratorPageTest, theRootOfADriveListsTheOtherDrives) {
    const std::filesystem::path folder = createEmptyFolder("page-drive").make_preferred();
    const SubstitutedDrive drive(folder);
    const std::string driveRoot = drive.getRoot(), root = folder.root_path().string();
    ASSERT_EQ(3u, driveRoot.size()) << "premise: a drive letter is free";
    CalibratorPage page(runNothing, TOKEN);
    const auto listPaths = [&](const std::string &path) {
        const nlohmann::json listing = parse(page.handle(createRequest("GET", "/api/browse", "", {{"path", path}})));
        std::vector<std::string> paths;
        for (const nlohmann::json &entry : listing.at("entries"))
            if (entry.at("isDirectory").get<bool>())
                paths.push_back(entry.at("path").get<std::string>());
        return paths;
    };
    const auto contains = [](const std::vector<std::string> &paths, const std::string &path) {
        return std::find(paths.begin(), paths.end(), path) != paths.end();
    };

    EXPECT_TRUE(contains(listPaths(root), driveRoot));
    EXPECT_FALSE(contains(listPaths(root), root)) << "the drive that is open is not another one";
    EXPECT_TRUE(contains(listPaths(driveRoot), root));
    EXPECT_FALSE(contains(listPaths(folder.string()), driveRoot)) << "a folder lists what it holds only";
}
#endif

TEST(CalibratorPageTest, thePageIsUsedOverASocket) {
    CalibratorPage page(runNothing, TOKEN);
    HttpServer server([&page](const HttpRequest &request) { return page.handle(request); });
    std::string errorMessage;
    ASSERT_TRUE(server.start(0, errorMessage)) << errorMessage;
    const int port = server.getPort();
    const std::string host = "\r\nHost: 127.0.0.1:" + std::to_string(port);

    const std::string index = fetch(port, "GET " + page.getAddressPath() + " HTTP/1.1" + host + "\r\n\r\n");
    EXPECT_EQ(0u, index.rfind("HTTP/1.1 200 OK", 0)) << index.substr(0, 200);
    EXPECT_NE(std::string::npos, index.find("<title>gtsamcalibrator</title>"));
    EXPECT_EQ(0u, fetch(port, "GET / HTTP/1.1" + host + "\r\n\r\n").rfind("HTTP/1.1 403 Forbidden", 0)) << "the address without the token";

    const std::string body = R"({"arguments": ["inspect", "x.batches"]})";
    const std::string run = fetch(port, "POST /api/run HTTP/1.1" + host + "\r\nX-Calibrator-Token: " + TOKEN + "\r\nContent-Length: " +
                                        std::to_string(body.size()) + "\r\n\r\n" + body);
    EXPECT_EQ(0u, run.rfind("HTTP/1.1 200 OK", 0)) << run.substr(0, 200);
    EXPECT_EQ(0u, fetch(port, "POST /api/run HTTP/1.1" + host + "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body)
            .rfind("HTTP/1.1 403 Forbidden", 0));
    page.waitForCommand();
    server.stop();
}

TEST(CalibratorPageTest, theArgumentsAfterGuiAreRead) {
    std::string errorMessage;
    const std::optional<PageOptions> defaults = parsePageArguments({}, errorMessage);
    ASSERT_TRUE(defaults.has_value());
    EXPECT_EQ(0, defaults->port);
    EXPECT_TRUE(defaults->shouldOpenBrowser);
    EXPECT_FALSE(defaults->shouldShowHelp);

    const std::optional<PageOptions> given = parsePageArguments({"--no-browser", "--port", "5990"}, errorMessage);
    ASSERT_TRUE(given.has_value()) << errorMessage;
    EXPECT_EQ(5990, given->port);
    EXPECT_FALSE(given->shouldOpenBrowser);
    EXPECT_EQ(65535, parsePageArguments({"--port=65535"}, errorMessage).value().port);
    EXPECT_TRUE(parsePageArguments({"--help"}, errorMessage).value().shouldShowHelp);

    EXPECT_FALSE(parsePageArguments({"--port"}, errorMessage).has_value());
    EXPECT_EQ("--port needs a value", errorMessage);
    for (const std::string value : {"80abc", "65536", "-1", "", "99999999999999999999"}) {
        EXPECT_FALSE(parsePageArguments({"--port", value}, errorMessage).has_value()) << value;
        EXPECT_EQ("--port must be a port number, 0 to 65535, not " + value, errorMessage);
    }
    EXPECT_FALSE(parsePageArguments({"logs.batches"}, errorMessage).has_value());
    EXPECT_EQ("gui has no option logs.batches; run gtsamcalibrator gui --help for its options", errorMessage);
}
