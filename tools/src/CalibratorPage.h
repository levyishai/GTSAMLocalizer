/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "HttpServer.h"

#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * The calibrator as a page in the user's browser: it serves an embedded page that builds a command line from a form, runs it here,
     * one at a time, streams its output, and shows the files it wrote.
     *
     * Only the browser the calibrator opened can use it. The page's address carries a random token, which the page sends back with
     * every request; without it nothing is served, so neither another website open in the browser nor another program or user on the
     * computer can run a command. A request's Host must be this computer, so a name that resolves here cannot either. Files are shown
     * and revealed only if the last command wrote them.
     */
    class CalibratorPage {
    public:
        /**
         * Runs one command line, printing to standard output and standard error, adds the files it wrote to writtenFiles, and returns
         * its exit code.
         */
        using CommandRunner = std::function<int(const std::vector<std::string> &arguments, std::vector<std::string> &writtenFiles)>;

        /**
         * @param runner the command line runner (runCommandLine on a large stack, or a stand-in for tests)
         * @param token  the secret the page's address and requests carry
         */
        CalibratorPage(CommandRunner runner, std::string token);

        ~CalibratorPage();

        CalibratorPage(const CalibratorPage &) = delete;

        CalibratorPage &operator=(const CalibratorPage &) = delete;

        /** Answers one request. It can be called from several threads. */
        HttpResponse handle(const HttpRequest &request);

        /** Blocks until the running command, if any, has finished. */
        void waitForCommand();

        /** The page's address after the host and port: its path, and its token as the query. */
        std::string getAddressPath() const;

        /** A random token, from the system's random device. */
        static std::string createToken();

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

        /** While it lives, what is printed to standard output and standard error goes to the page instead. */
        class OutputCapture {
        public:
            explicit OutputCapture(CalibratorPage &page);

            ~OutputCapture();

            OutputCapture(const OutputCapture &) = delete;

            OutputCapture &operator=(const OutputCapture &) = delete;

        private:
            CaptureBuffer outputBuffer, errorBuffer;
            std::streambuf *previousOutput, *previousError;
        };

        HttpResponse answerPageRequest(const HttpRequest &request) const;

        HttpResponse answerApiRequest(const HttpRequest &request);

        HttpResponse startCommand(const HttpRequest &request);

        /** The command's thread: runs it with its output captured, then records how it ended. */
        void runCommand(const std::vector<std::string> &arguments);

        HttpResponse describeJob(const HttpRequest &request);

        HttpResponse browse(const HttpRequest &request) const;

        HttpResponse readFile(const HttpRequest &request) const;

        HttpResponse reveal(const HttpRequest &request) const;

        bool isForThisComputer(const HttpRequest &request) const;

        /** Whether one of a request's query parameters or headers is the page's token. */
        bool isToken(const std::map<std::string, std::string> &values, const std::string &name) const;

        /** Whether the last command wrote this file: the only files the page shows and reveals. */
        bool isWrittenFile(const std::string &path) const;

        void append(const char *text, std::streamsize count, bool isError);

        const CommandRunner runner;
        const std::string token;

        mutable std::mutex mutex;
        std::thread commandThread;
        bool isRunning = false;
        int exitCode = 0;
        std::vector<OutputChunk> output;
        std::vector<std::string> writtenFiles;
    };

    /** What the arguments after "gui" ask for. */
    struct PageOptions {
        /** The port to serve on, or 0 for any free one. */
        int port = 0;
        bool shouldOpenBrowser = true;
        bool shouldShowHelp = false;
    };

    /**
     * Reads the arguments after "gui": --port <port> (or --port=<port>), --no-browser, --help.
     *
     * @param errorMessage set to the reason when they are wrong
     * @return the options, or nothing
     */
    std::optional<PageOptions> parsePageArguments(const std::vector<std::string> &arguments, std::string &errorMessage);

    /**
     * Serves the page, prints its address and opens it in the browser. The page is served until the process is stopped, so this returns
     * only when there is nothing to serve.
     *
     * @param arguments the arguments after "gui"
     * @return the exit code: 0 after showing the help, 1 when it cannot serve, 2 when the arguments are wrong
     */
    int serveCalibratorPage(const std::vector<std::string> &arguments);
}
