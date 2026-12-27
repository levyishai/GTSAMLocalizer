#include "CalibratorPage.h"

#include "CommandDescriptions.h"
#include "CommandLine.h"
#include "Commands.h"
#include "LargeStack.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <iterator>
#include <random>
#include <sstream>

#if defined(_WIN32)
#define NOMINMAX
#include <windows.h>
#include <shellapi.h>
#else
#include <spawn.h>
#include <sys/wait.h>
extern char **environ;
#endif

namespace gtsamlocalizer::tools {
    /** The page, tools/gui/index.html, embedded at build time (tools/CMakeLists.txt). */
    extern const unsigned char CALIBRATOR_PAGE_HTML[];
    extern const size_t CALIBRATOR_PAGE_HTML_SIZE;

    namespace {
        /** The largest file the page may view: reports and results are far smaller. */
        constexpr std::uintmax_t MAXIMUM_VIEWED_FILE_BYTES = 8 * 1024 * 1024;
        constexpr const char *TOKEN_PLACEHOLDER = "__TOKEN__";

        HttpResponse createJsonResponse(const nlohmann::json &json, int status = 200) {
            HttpResponse response;
            response.status = status;
            // A file or a report with bytes that are not UTF-8 is still shown, with those bytes replaced.
            response.body = json.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
            return response;
        }

        HttpResponse createError(int status, const std::string &message) {
            return createJsonResponse({{"error", message}}, status);
        }

        std::string toUtf8(const std::filesystem::path &path) {
            const auto text = path.u8string();
            return std::string(text.begin(), text.end());
        }

        std::filesystem::path fromUtf8(const std::string &text) {
            return std::filesystem::u8path(text);
        }

        /** Starts a program without a shell, so a path cannot be read as a command, and without waiting for it. */
        void launch(const std::vector<std::string> &arguments) {
#if defined(_WIN32)
            std::string commandLine;
            for (const std::string &argument : arguments)
                commandLine += (commandLine.empty() ? "" : " ") + argument;
            STARTUPINFOA startup{};
            startup.cb = sizeof(startup);
            PROCESS_INFORMATION process{};
            if (CreateProcessA(nullptr, commandLine.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &startup, &process)) {
                CloseHandle(process.hThread);
                CloseHandle(process.hProcess);
            }
#else
            std::vector<char *> argv;
            std::vector<std::string> copies = arguments;
            for (std::string &argument : copies)
                argv.push_back(argument.data());
            argv.push_back(nullptr);
            pid_t pid;
            if (posix_spawnp(&pid, argv[0], nullptr, nullptr, argv.data(), environ) == 0) {
                // A finished opener is collected later by nobody; it is a short-lived helper, so its exit status is not needed.
                (void) pid;
            }
#endif
        }

        void openInBrowser(const std::string &url) {
#if defined(_WIN32)
            ShellExecuteA(nullptr, "open", url.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#elif defined(__APPLE__)
            launch({"open", url});
#else
            launch({"xdg-open", url});
#endif
        }
    }

    CalibratorPage::CaptureBuffer::CaptureBuffer(CalibratorPage &page, bool isError) : page(page), isError(isError) {
    }

    int CalibratorPage::CaptureBuffer::overflow(int character) {
        if (character != traits_type::eof()) {
            const char text = static_cast<char>(character);
            page.append(&text, 1, isError);
        }
        return character;
    }

    std::streamsize CalibratorPage::CaptureBuffer::xsputn(const char *text, std::streamsize count) {
        page.append(text, count, isError);
        return count;
    }

    CalibratorPage::CalibratorPage(CommandRunner runner, std::string token) : runner(std::move(runner)), token(std::move(token)) {
    }

    CalibratorPage::~CalibratorPage() {
        waitForCommand();
    }

    void CalibratorPage::waitForCommand() {
        if (commandThread.joinable())
            commandThread.join();
    }

    std::string CalibratorPage::createToken() {
        std::random_device device;
        std::ostringstream text;
        for (int i = 0; i < 4; i++)
            text << std::hex << device();
        return text.str();
    }

    void CalibratorPage::setPort(int newPort) {
        port = newPort;
    }

    HttpResponse CalibratorPage::handle(const HttpRequest &request) {
        if (!isAllowed(request))
            return createError(403, "This page only answers itself, on this computer");
        if (request.method == "GET" && (request.path == "/" || request.path == "/index.html"))
            return serveIndex();
        if (request.path.rfind("/api/", 0) == 0) {
            const auto header = request.headers.find("x-calibrator-token");
            if (header == request.headers.end() || header->second != token)
                return createError(403, "The request does not come from the calibrator's page");
        }
        try {
            if (request.method == "GET" && request.path == "/api/describe")
                return HttpResponse{200, "application/json; charset=utf-8", describeCommandsAsJson()};
            if (request.method == "POST" && request.path == "/api/run")
                return startCommand(request);
            if (request.method == "GET" && request.path == "/api/job")
                return describeJob(request);
            if (request.method == "GET" && request.path == "/api/browse")
                return browse(request);
            if (request.method == "GET" && request.path == "/api/file")
                return readFile(request);
            if (request.method == "POST" && request.path == "/api/reveal")
                return reveal(request);
        } catch (const std::exception &exception) {
            return createError(400, exception.what());
        }
        return createError(404, "No such page");
    }

    bool CalibratorPage::isAllowed(const HttpRequest &request) const {
        const auto host = request.headers.find("host");
        if (host == request.headers.end())
            return false;
        const std::string suffix = port > 0 ? ":" + std::to_string(port) : "";
        return host->second == "127.0.0.1" + suffix || host->second == "localhost" + suffix;
    }

    HttpResponse CalibratorPage::serveIndex() const {
        std::string page(reinterpret_cast<const char *>(CALIBRATOR_PAGE_HTML), CALIBRATOR_PAGE_HTML_SIZE);
        const size_t placeholder = page.find(TOKEN_PLACEHOLDER);
        if (placeholder != std::string::npos)
            page.replace(placeholder, std::string(TOKEN_PLACEHOLDER).size(), token);
        return HttpResponse{200, "text/html; charset=utf-8", page};
    }

    HttpResponse CalibratorPage::startCommand(const HttpRequest &request) {
        const nlohmann::json body = nlohmann::json::parse(request.body);
        const std::vector<std::string> arguments = body.at("arguments").get<std::vector<std::string>>();
        if (arguments.empty())
            return createError(400, "No command");
        std::lock_guard<std::mutex> lock(mutex);
        if (isRunning)
            return createError(409, "A command is already running");
        if (commandThread.joinable())
            commandThread.join();
        isRunning = true;
        exitCode = 0;
        output.clear();
        writtenFiles.clear();
        startTime = std::filesystem::file_time_type::clock::now();
        commandThread = std::thread([this, arguments] {
            CaptureBuffer outputBuffer(*this, false), errorBuffer(*this, true);
            std::streambuf *const previousOutput = std::cout.rdbuf(&outputBuffer);
            std::streambuf *const previousError = std::cerr.rdbuf(&errorBuffer);
            const int code = runner(arguments);
            std::cout.flush();
            std::cerr.flush();
            std::cout.rdbuf(previousOutput);
            std::cerr.rdbuf(previousError);
            const std::vector<std::string> files = findWrittenFiles(arguments);
            std::lock_guard<std::mutex> finishedLock(mutex);
            exitCode = code;
            writtenFiles = files;
            isRunning = false;
        });
        return createJsonResponse({{"started", true}});
    }

    void CalibratorPage::append(const char *text, std::streamsize count, bool isError) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!output.empty() && output.back().isError == isError)
            output.back().text.append(text, static_cast<size_t>(count));
        else
            output.push_back({std::string(text, static_cast<size_t>(count)), isError});
    }

    HttpResponse CalibratorPage::describeJob(const HttpRequest &request) {
        const auto since = request.query.find("since");
        // The page asks from a character offset into the whole output, so chunks that grew since its last read come back in part.
        const size_t from = since == request.query.end() ? 0 : static_cast<size_t>(std::stoull(since->second));
        std::lock_guard<std::mutex> lock(mutex);
        nlohmann::json chunks = nlohmann::json::array();
        size_t offset = 0;
        for (const OutputChunk &chunk : output) {
            const size_t end = offset + chunk.text.size();
            if (end > from)
                chunks.push_back({{"text", chunk.text.substr(from > offset ? from - offset : 0)}, {"isError", chunk.isError}});
            offset = end;
        }
        return createJsonResponse({{"isRunning", isRunning}, {"exitCode", exitCode}, {"output", chunks}, {"next", offset},
                                   {"files", writtenFiles}});
    }

    std::vector<std::string> CalibratorPage::findWrittenFiles(const std::vector<std::string> &arguments) const {
        std::string errorMessage;
        const std::optional<Options> options = parseCommandLine(arguments, errorMessage);
        if (!options.has_value() || !options->command.has_value() || options->shouldShowHelp || options->command == Command::INSPECT)
            return {};
        const bool hasDefaultFolder = options->command != Command::BENCHMARK;
        if (!options->outputDirectory.has_value() && !hasDefaultFolder)
            return {};
        const std::filesystem::path folder = std::filesystem::absolute(fromUtf8(options->outputDirectory.value_or(DEFAULT_OUTPUT_DIRECTORY)));
        std::vector<std::string> files;
        std::error_code error;
        for (std::filesystem::directory_iterator entry(folder, error), end; !error && entry != end; entry.increment(error))
            if (entry->is_regular_file() && entry->last_write_time() >= startTime)
                files.push_back(toUtf8(entry->path()));
        std::sort(files.begin(), files.end());
        return files;
    }

    HttpResponse CalibratorPage::browse(const HttpRequest &request) const {
        const auto requested = request.query.find("path");
        std::filesystem::path folder = requested == request.query.end() || requested->second.empty() ? std::filesystem::current_path()
                                                                                                     : fromUtf8(requested->second);
        std::error_code error;
        folder = std::filesystem::absolute(folder, error).lexically_normal();
        if (!std::filesystem::is_directory(folder, error))
            return createError(404, toUtf8(folder) + " is not a folder");
        nlohmann::json entries = nlohmann::json::array();
        std::vector<std::filesystem::directory_entry> found;
        for (std::filesystem::directory_iterator entry(folder, std::filesystem::directory_options::skip_permission_denied, error), end;
             !error && entry != end; entry.increment(error))
            found.push_back(*entry);
        std::sort(found.begin(), found.end(), [](const auto &first, const auto &second) {
            std::error_code ignored;
            const bool isFirstFolder = first.is_directory(ignored), isSecondFolder = second.is_directory(ignored);
            return isFirstFolder != isSecondFolder ? isFirstFolder : first.path().filename() < second.path().filename();
        });
        for (const std::filesystem::directory_entry &entry : found) {
            std::error_code ignored;
            entries.push_back({{"name", toUtf8(entry.path().filename())}, {"path", toUtf8(entry.path())},
                               {"isDirectory", entry.is_directory(ignored)}});
        }
        std::filesystem::path parent = folder.parent_path();
        if (parent.empty())
            parent = folder;
        return createJsonResponse({{"path", toUtf8(folder)}, {"parent", toUtf8(parent)}, {"entries", entries}});
    }

    HttpResponse CalibratorPage::readFile(const HttpRequest &request) const {
        const auto requested = request.query.find("path");
        if (requested == request.query.end())
            return createError(400, "No file");
        const std::filesystem::path path = fromUtf8(requested->second);
        std::error_code error;
        if (!std::filesystem::is_regular_file(path, error))
            return createError(404, requested->second + " is not a file");
        if (std::filesystem::file_size(path, error) > MAXIMUM_VIEWED_FILE_BYTES)
            return createError(413, requested->second + " is too large to view here");
        std::ifstream file(path, std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        return createJsonResponse({{"text", text}});
    }

    HttpResponse CalibratorPage::reveal(const HttpRequest &request) const {
        const std::filesystem::path path = fromUtf8(nlohmann::json::parse(request.body).at("path").get<std::string>());
        std::error_code error;
        if (!std::filesystem::exists(path, error))
            return createError(404, toUtf8(path) + " does not exist");
#if defined(_WIN32)
        // A Windows path cannot hold a quote, so quoting it is enough.
        launch({"explorer", "/select,\"" + toUtf8(std::filesystem::absolute(path)) + "\""});
#elif defined(__APPLE__)
        launch({"open", "-R", toUtf8(path)});
#else
        launch({"xdg-open", toUtf8(std::filesystem::is_directory(path) ? path : path.parent_path())});
#endif
        return createJsonResponse({{"revealed", true}});
    }

    int serveCalibratorPage(const std::vector<std::string> &arguments, std::ostream &console) {
        int port = 0;
        bool shouldOpenBrowser = true;
        for (size_t i = 0; i < arguments.size(); i++) {
            if (arguments[i] == "--no-browser") {
                shouldOpenBrowser = false;
            } else if (arguments[i] == "--port" && i + 1 < arguments.size()) {
                try {
                    port = std::stoi(arguments[++i]);
                } catch (const std::exception &) {
                    port = -1;
                }
                if (port < 0 || port > 65535) {
                    console << "error: --port must be a port number, 0 to 65535\n";
                    return 2;
                }
            } else {
                console << "error: gui takes only --port <port> and --no-browser, not " << arguments[i] << "\n";
                return 2;
            }
        }
        CalibratorPage page([](const std::vector<std::string> &commandLine) {
            std::string warning;
            const int code = runOnLargeStack([&] { return runCommandLine(commandLine); }, warning);
            if (!warning.empty())
                std::cerr << "warning: " << warning << "\n";
            return code;
        }, CalibratorPage::createToken());
        HttpServer server([&page](const HttpRequest &request) { return page.handle(request); });
        std::string errorMessage;
        if (!server.start(port, errorMessage)) {
            console << "error: " << errorMessage << "\n";
            return 1;
        }
        page.setPort(server.getPort());
        const std::string url = "http://127.0.0.1:" + std::to_string(server.getPort()) + "/";
        console << "gtsamcalibrator is open at " << url << "\nIt runs in this window, on this computer only: close the window (or press "
                   "Ctrl+C) to stop it.\n" << std::flush;
        if (shouldOpenBrowser)
            openInBrowser(url);
        // The server answers on its own thread; this one only keeps the process alive until it is stopped.
        while (true)
            std::this_thread::sleep_for(std::chrono::hours(1));
    }
}
