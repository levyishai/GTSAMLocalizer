#include "CalibratorPage.h"

#include "CommandDescriptions.h"
#include "Commands.h"
#include "LargeStack.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <random>
#include <sstream>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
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
        constexpr int MAXIMUM_PORT = 65535;
        /** The port a browser leaves out of the Host header. */
        constexpr int DEFAULT_HTTP_PORT = 80;
        constexpr const char *TOKEN_QUERY_PARAMETER = "token";
        constexpr const char *TOKEN_HEADER = "x-calibrator-token";

        constexpr const char *PAGE_HELP = R"(gtsamcalibrator gui [--port <port>] [--no-browser]

Opens the calibrator as a page in the web browser: every command as a form, with file pickers, the command line each run uses, the
report as it runs and the result files. The page is served on this computer only (127.0.0.1), and only at the address printed here,
which carries a token made for this run. Close the calibrator's window, or press Ctrl+C in it, to stop it.

  --port <port>   The port to serve on (default: any free one).
  --no-browser    Prints the address without opening it in the browser.
)";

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

        bool isAllDigits(const std::string &text) {
            return !text.empty() && std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isdigit(c) != 0; });
        }

        /** @return the number a text of digits only spells, when it is at most the maximum */
        std::optional<size_t> parseNumber(const std::string &text, size_t maximum) {
            if (!isAllDigits(text) || text.size() > std::to_string(maximum).size())
                return std::nullopt;
            const unsigned long long number = std::stoull(text);
            return number <= maximum ? std::optional<size_t>(static_cast<size_t>(number)) : std::nullopt;
        }

#if defined(_WIN32)
        /**
         * @return the roots of the computer's other drives, such as D:\, when the folder is the root of one: a root has no parent folder to
         * go up to, and logs are often on a USB stick
         */
        std::vector<std::filesystem::path> findOtherDrives(const std::filesystem::path &folder) {
            std::vector<std::filesystem::path> drives;
            if (folder != folder.root_path())
                return drives;
            const DWORD existingDrives = GetLogicalDrives();
            for (int i = 0; i < 26; i++) {
                const std::filesystem::path drive = std::string(1, static_cast<char>('A' + i)) + ":\\";
                if ((existingDrives >> i & 1) != 0 && _wcsicmp(drive.c_str(), folder.c_str()) != 0)
                    drives.push_back(drive);
            }
            return drives;
        }

        bool openInBrowser(const std::string &url) {
            return reinterpret_cast<INT_PTR>(ShellExecuteA(nullptr, "open", url.c_str(), nullptr, nullptr, SW_SHOWNORMAL)) > 32;
        }

        /**
         * Opens the file's folder with the file selected. File Explorer is started by its full path: its bare name would be looked for
         * in the calibrator's folder and the current one first, where a downloaded folder could hold another program of that name.
         */
        bool revealInFileManager(const std::filesystem::path &path) {
            wchar_t windowsDirectory[MAX_PATH];
            const UINT length = GetWindowsDirectoryW(windowsDirectory, MAX_PATH);
            if (length == 0 || length >= MAX_PATH)
                return false;
            const std::wstring explorer = std::wstring(windowsDirectory, length) + L"\\explorer.exe";
            // A Windows path cannot hold a quote, so quoting it is enough.
            std::wstring commandLine = L"\"" + explorer + L"\" /select,\"" + path.wstring() + L"\"";
            STARTUPINFOW startup{};
            startup.cb = sizeof(startup);
            PROCESS_INFORMATION process{};
            if (!CreateProcessW(explorer.c_str(), commandLine.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &startup, &process))
                return false;
            CloseHandle(process.hThread);
            CloseHandle(process.hProcess);
            return true;
        }
#else
        /** Every folder is below the one root here, so there is nothing else to go to. */
        std::vector<std::filesystem::path> findOtherDrives(const std::filesystem::path &) {
            return {};
        }

        /** Starts a program without a shell, so a path cannot be read as a command, and without waiting for it. */
        bool launch(std::vector<std::string> arguments) {
            std::vector<char *> argumentPointers;
            for (std::string &argument : arguments)
                argumentPointers.push_back(argument.data());
            argumentPointers.push_back(nullptr);
            pid_t process;
            if (posix_spawnp(&process, argumentPointers[0], nullptr, nullptr, argumentPointers.data(), environ) != 0)
                return false;
            // Its exit status is collected once it ends, so it does not stay behind as a finished process nobody waited for.
            std::thread([process] {
                int status;
                waitpid(process, &status, 0);
            }).detach();
            return true;
        }

#if defined(__APPLE__)
        bool openInBrowser(const std::string &url) {
            return launch({"open", url});
        }

        bool revealInFileManager(const std::filesystem::path &path) {
            return launch({"open", "-R", toUtf8(path)});
        }
#else
        bool openInBrowser(const std::string &url) {
            return launch({"xdg-open", url});
        }

        bool revealInFileManager(const std::filesystem::path &path) {
            return launch({"xdg-open", toUtf8(path.parent_path())});
        }
#endif
#endif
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

    CalibratorPage::OutputCapture::OutputCapture(CalibratorPage &page)
            : outputBuffer(page, false), errorBuffer(page, true), previousOutput(std::cout.rdbuf(&outputBuffer)),
              previousError(std::cerr.rdbuf(&errorBuffer)) {
    }

    CalibratorPage::OutputCapture::~OutputCapture() {
        std::cout.flush();
        std::cerr.flush();
        std::cout.rdbuf(previousOutput);
        std::cerr.rdbuf(previousError);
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

    std::string CalibratorPage::getAddressPath() const {
        return std::string("/?") + TOKEN_QUERY_PARAMETER + "=" + token;
    }

    std::string CalibratorPage::createToken() {
        std::random_device device;
        std::ostringstream text;
        for (int i = 0; i < 4; i++)
            text << std::hex << std::setw(8) << std::setfill('0') << device();
        return text.str();
    }

    HttpResponse CalibratorPage::handle(const HttpRequest &request) {
        if (!isForThisComputer(request))
            return createError(403, "This page only answers itself, on this computer");
        if (request.path == "/")
            return answerPageRequest(request);
        if (request.path.rfind("/api/", 0) == 0)
            return answerApiRequest(request);
        return createError(404, "No such page");
    }

    bool CalibratorPage::isForThisComputer(const HttpRequest &request) const {
        const auto host = request.headers.find("host");
        if (host == request.headers.end())
            return false;
        for (const std::string name : {"127.0.0.1", "localhost"})
            if (host->second == name + ":" + std::to_string(request.serverPort) ||
                (request.serverPort == DEFAULT_HTTP_PORT && host->second == name))
                return true;
        return false;
    }

    bool CalibratorPage::isToken(const std::map<std::string, std::string> &values, const std::string &name) const {
        const auto value = values.find(name);
        return value != values.end() && value->second == token;
    }

    HttpResponse CalibratorPage::answerPageRequest(const HttpRequest &request) const {
        if (request.method != "GET" || !isToken(request.query, TOKEN_QUERY_PARAMETER))
            return HttpResponse{403, "text/plain; charset=utf-8",
                                "Open the calibrator's page with the whole address gtsamcalibrator printed: it carries the page's token.\n"};
        return HttpResponse{200, "text/html; charset=utf-8",
                            std::string(reinterpret_cast<const char *>(CALIBRATOR_PAGE_HTML), CALIBRATOR_PAGE_HTML_SIZE)};
    }

    HttpResponse CalibratorPage::answerApiRequest(const HttpRequest &request) {
        if (!isToken(request.headers, TOKEN_HEADER))
            return createError(403, "The request does not come from the calibrator's page");
        try {
            if (request.method == "GET" && request.path == "/api/describe") {
                HttpResponse response;
                response.body = describeCommandsAsJson();
                return response;
            }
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
        commandThread = std::thread([this, arguments] { runCommand(arguments); });
        return createJsonResponse({{"started", true}});
    }

    void CalibratorPage::runCommand(const std::vector<std::string> &arguments) {
        int code = 3;
        std::vector<std::string> files;
        {
            const OutputCapture capture(*this);
            // Nothing may leave the thread: that would end the process.
            try {
                code = runner(arguments, files);
            } catch (const std::exception &exception) {
                std::cerr << "error: the command stopped on an unexpected problem: " << exception.what() << "\n";
            } catch (...) {
                std::cerr << "error: the command stopped on an unexpected problem\n";
            }
        }
        std::lock_guard<std::mutex> lock(mutex);
        exitCode = code;
        writtenFiles = std::move(files);
        isRunning = false;
    }

    void CalibratorPage::append(const char *text, std::streamsize count, bool isError) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!output.empty() && output.back().isError == isError)
            output.back().text.append(text, static_cast<size_t>(count));
        else
            output.push_back({std::string(text, static_cast<size_t>(count)), isError});
    }

    HttpResponse CalibratorPage::describeJob(const HttpRequest &request) {
        // The page asks from a character offset into the whole output, so chunks that grew since its last read come back in part.
        size_t from = 0;
        const auto since = request.query.find("since");
        if (since != request.query.end()) {
            const std::optional<size_t> offset = parseNumber(since->second, std::numeric_limits<size_t>::max() / 2);
            if (!offset.has_value())
                return createError(400, "since must be an offset into the output");
            from = offset.value();
        }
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

    HttpResponse CalibratorPage::browse(const HttpRequest &request) const {
        const auto requested = request.query.find("path");
        std::filesystem::path folder = requested == request.query.end() || requested->second.empty() ? std::filesystem::current_path()
                                                                                                     : fromUtf8(requested->second);
        std::error_code error;
        folder = std::filesystem::absolute(folder, error).lexically_normal();
        if (!std::filesystem::is_directory(folder, error))
            return createError(404, toUtf8(folder) + " is not a folder");
        nlohmann::json entries = nlohmann::json::array();
        for (const std::filesystem::path &drive : findOtherDrives(folder))
            entries.push_back({{"name", toUtf8(drive)}, {"path", toUtf8(drive)}, {"isDirectory", true}});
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

    bool CalibratorPage::isWrittenFile(const std::string &path) const {
        std::lock_guard<std::mutex> lock(mutex);
        return std::find(writtenFiles.begin(), writtenFiles.end(), path) != writtenFiles.end();
    }

    HttpResponse CalibratorPage::readFile(const HttpRequest &request) const {
        const auto requested = request.query.find("path");
        if (requested == request.query.end())
            return createError(400, "No file");
        if (!isWrittenFile(requested->second))
            return createError(403, requested->second + " is not a file the last command wrote");
        const std::filesystem::path path = fromUtf8(requested->second);
        std::error_code error;
        if (!std::filesystem::is_regular_file(path, error))
            return createError(404, requested->second + " is not a file");
        const std::uintmax_t size = std::filesystem::file_size(path, error);
        if (error || size > MAXIMUM_VIEWED_FILE_BYTES)
            return createError(413, requested->second + " is too large to view here");
        std::ifstream file(path, std::ios::binary);
        if (!file)
            return createError(500, requested->second + " could not be opened");
        const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        return createJsonResponse({{"text", text}});
    }

    HttpResponse CalibratorPage::reveal(const HttpRequest &request) const {
        const std::string requested = nlohmann::json::parse(request.body).at("path").get<std::string>();
        if (!isWrittenFile(requested))
            return createError(403, requested + " is not a file the last command wrote");
        const std::filesystem::path path = fromUtf8(requested);
        std::error_code error;
        if (!std::filesystem::exists(path, error))
            return createError(404, requested + " does not exist");
        if (!revealInFileManager(std::filesystem::absolute(path, error)))
            return createError(500, "The file manager could not be opened");
        return createJsonResponse({{"revealed", true}});
    }

    std::optional<PageOptions> parsePageArguments(const std::vector<std::string> &arguments, std::string &errorMessage) {
        static const std::string portOption = "--port";
        PageOptions options;
        for (size_t i = 0; i < arguments.size(); i++) {
            const std::string &argument = arguments[i];
            if (argument == "--help" || argument == "-h") {
                options.shouldShowHelp = true;
            } else if (argument == "--no-browser") {
                options.shouldOpenBrowser = false;
            } else if (argument == portOption || argument.rfind(portOption + "=", 0) == 0) {
                const bool isJoined = argument != portOption;
                if (!isJoined && i + 1 == arguments.size()) {
                    errorMessage = "--port needs a value";
                    return std::nullopt;
                }
                const std::string value = isJoined ? argument.substr(portOption.size() + 1) : arguments[++i];
                const std::optional<size_t> port = parseNumber(value, MAXIMUM_PORT);
                if (!port.has_value()) {
                    errorMessage = "--port must be a port number, 0 to " + std::to_string(MAXIMUM_PORT) + ", not " + value;
                    return std::nullopt;
                }
                options.port = static_cast<int>(port.value());
            } else {
                errorMessage = "gui has no option " + argument + "; run gtsamcalibrator gui --help for its options";
                return std::nullopt;
            }
        }
        return options;
    }

    int serveCalibratorPage(const std::vector<std::string> &arguments) {
        std::string errorMessage;
        const std::optional<PageOptions> options = parsePageArguments(arguments, errorMessage);
        if (!options.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 2;
        }
        if (options->shouldShowHelp) {
            std::cout << PAGE_HELP;
            return 0;
        }
        CalibratorPage page([](const std::vector<std::string> &commandLine, std::vector<std::string> &writtenFiles) {
            return runOnLargeStack([&] { return runCommandLine(commandLine, writtenFiles); });
        }, CalibratorPage::createToken());
        HttpServer server([&page](const HttpRequest &request) { return page.handle(request); });
        if (!server.start(options->port, errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        const std::string url = "http://127.0.0.1:" + std::to_string(server.getPort()) + page.getAddressPath();
        std::cout << "gtsamcalibrator is open at " << url << "\nIt runs in this window, on this computer only: close the window (or press "
                     "Ctrl+C) to stop it.\n" << std::flush;
        if (options->shouldOpenBrowser && !openInBrowser(url))
            std::cout << "No browser could be opened: open the address in one.\n" << std::flush;
        // The server answers on its own threads; this one only keeps the process alive until it is stopped.
        while (true)
            std::this_thread::sleep_for(std::chrono::hours(1));
    }
}
