#pragma once

#include "HttpServer.h"

#include <chrono>
#include <filesystem>
#include <functional>
#include <mutex>
#include <ostream>
#include <string>
#include <thread>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * The calibrator as a page in the user's browser: it serves an embedded page that builds a command line from a form, runs it here,
     * one at a time, streams its output, and lists the files it wrote. Requests must carry the page's token, which only the page served
     * from here has, so another website open in the browser cannot start a command; and their Host must be this computer, so a name
     * that resolves here cannot either.
     */
    class CalibratorPage {
    public:
        /** Runs one command line, printing to standard output and standard error, and returns its exit code. */
        using CommandRunner = std::function<int(const std::vector<std::string> &arguments)>;

        /**
         * @param runner the command line runner (runCommandLine on a large stack, or a stand-in for tests)
         * @param token  the secret the page's requests carry
         */
        CalibratorPage(CommandRunner runner, std::string token);

        ~CalibratorPage();

        CalibratorPage(const CalibratorPage &) = delete;

        CalibratorPage &operator=(const CalibratorPage &) = delete;

        /** Answers one request. Public so tests can call it without a socket. */
        HttpResponse handle(const HttpRequest &request);

        /** Blocks until the running command, if any, has finished. */
        void waitForCommand();

        /** A random token, from the system's random device. */
        static std::string createToken();

        /** The host names a request may carry: this computer's, on this port. */
        void setPort(int port);

    private:
        struct OutputChunk {
            std::string text;
            bool isError = false;
        };

        /** Collects one stream's output, from the command's thread, for the page to read from another. */
        class CaptureBuffer : public std::streambuf {
        public:
            CaptureBuffer(CalibratorPage &page, bool isError);

        protected:
            int overflow(int character) override;

            std::streamsize xsputn(const char *text, std::streamsize count) override;

        private:
            CalibratorPage &page;
            bool isError;
        };

        HttpResponse serveIndex() const;

        HttpResponse startCommand(const HttpRequest &request);

        HttpResponse describeJob(const HttpRequest &request);

        HttpResponse browse(const HttpRequest &request) const;

        HttpResponse readFile(const HttpRequest &request) const;

        HttpResponse reveal(const HttpRequest &request) const;

        bool isAllowed(const HttpRequest &request) const;

        void append(const char *text, std::streamsize count, bool isError);

        std::vector<std::string> findWrittenFiles(const std::vector<std::string> &arguments) const;

        CommandRunner runner;
        std::string token;
        int port = 0;

        std::mutex mutex;
        std::thread commandThread;
        bool isRunning = false;
        int exitCode = 0;
        std::vector<OutputChunk> output;
        std::vector<std::string> writtenFiles;
        std::filesystem::file_time_type startTime;
    };

    /**
     * Serves the page until the process is stopped, and opens it in the browser.
     *
     * @param arguments the arguments after "gui": --port <port>, --no-browser
     * @param console   where to say the address
     * @return the exit code, if serving fails
     */
    int serveCalibratorPage(const std::vector<std::string> &arguments, std::ostream &console);
}
