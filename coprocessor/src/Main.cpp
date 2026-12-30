// The coprocessor program: runs the localizer for robot code over NetworkTables, as a service on a coprocessor. Robot code's
// GTSAMCoprocessorRunner sends each loop's batch; the program answers with its result. This file is the network and the command line;
// what is done with each message is in CoprocessorProgram, which the library's tests run without a network.

#include "gtsamlocalizer/CoprocessorProgram.h"
#include "gtsamlocalizer/CoprocessorProtocol.h"
#include "gtsamlocalizer/Version.h"

#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/NetworkTableListener.hpp>
#include <wpi/nt/RawTopic.hpp>
#include <wpi/util/Synchronization.hpp>

#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
    using namespace gtsamlocalizer;
    namespace protocol = gtsamlocalizer::CoprocessorProtocol;

    /** How often the state is published at least, and so how long the program waits for a message at most. */
    constexpr std::chrono::milliseconds STATE_PERIOD{200};
    /** The largest team number an address 10.TE.AM.2 can hold. */
    constexpr int MAXIMUM_TEAM_NUMBER = 25599;
    constexpr int MAXIMUM_PORT = 65535;
    constexpr int WRONG_USAGE_EXIT_CODE = 2;

    constexpr const char *HELP = R"(gtsamlocalizer-coprocessor: runs GTSAMLocalizer for robot code, over NetworkTables

Usage: gtsamlocalizer-coprocessor --team <number> [--name <name>]
       gtsamlocalizer-coprocessor --server <address> [--port <port>] [--name <name>]

  --team <number>     Connects to the robot of this team number, as WPILib does (10.TE.AM.2, or its SystemCore's announcement).
  --server <address>  Connects to the NetworkTables server at this address instead, such as 127.0.0.1 for a simulated robot.
  --port <port>       The server's NetworkTables port, with --server (default: NetworkTables' own, 5810).
  --name <name>       The localizer's name, as robot code gives it to GTSAMCoprocessorRunner (default: localizer).
  --version           Prints the program's version, which must be the one of the library in robot code.
  --help              Prints this text.

  --allow-fault-injection  For the library's own tests: honors the request that makes the solver fail.

It runs until it is stopped. Run it as a service, so it starts with the coprocessor and restarts after a failure.
)";

    struct Arguments {
        std::optional<int> team;
        std::optional<std::string> server;
        std::optional<int> port;
        std::string name = "localizer";
        bool isFaultInjectionAllowed = false;
        bool isHelpRequested = false;
        bool isVersionRequested = false;
    };

    /** A command line the program cannot run with; its message says which argument and why. */
    struct UsageError : std::runtime_error {
        using std::runtime_error::runtime_error;
    };

    int parseNumber(const std::string &argument, const std::string &text, int minimum, int maximum) {
        int value = 0;
        const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
        if (error != std::errc() || end != text.data() + text.size() || value < minimum || value > maximum)
            throw UsageError(argument + " takes a whole number from " + std::to_string(minimum) + " to " + std::to_string(maximum) + ", not \"" +
                             text + "\"");
        return value;
    }

    void checkCombination(const Arguments &arguments) {
        if (arguments.team.has_value() && arguments.server.has_value())
            throw UsageError("--team and --server cannot both be given");
        if (!arguments.team.has_value() && !arguments.server.has_value())
            throw UsageError("one of --team and --server is needed");
        if (arguments.port.has_value() && !arguments.server.has_value())
            throw UsageError("--port goes with --server; with --team the port is NetworkTables' own");
        if (arguments.name.empty() || arguments.name.find('/') != std::string::npos)
            throw UsageError("--name takes a name without \"/\", not \"" + arguments.name + "\"");
    }

    Arguments parseArguments(int argumentCount, char **argumentValues) {
        Arguments arguments;
        for (int i = 1; i < argumentCount; i++) {
            const std::string argument = argumentValues[i];
            if (argument == "--help") {
                arguments.isHelpRequested = true;
                return arguments;
            }
            if (argument == "--version") {
                arguments.isVersionRequested = true;
                return arguments;
            }
            if (argument == "--allow-fault-injection") {
                arguments.isFaultInjectionAllowed = true;
                continue;
            }
            if (argument != "--team" && argument != "--server" && argument != "--port" && argument != "--name")
                throw UsageError("\"" + argument + "\" is not an option");
            if (i + 1 >= argumentCount)
                throw UsageError(argument + " needs a value");
            const std::string value = argumentValues[++i];
            if (argument == "--team")
                arguments.team = parseNumber(argument, value, 1, MAXIMUM_TEAM_NUMBER);
            else if (argument == "--server")
                arguments.server = value;
            else if (argument == "--port")
                arguments.port = parseNumber(argument, value, 1, MAXIMUM_PORT);
            else
                arguments.name = value;
        }
        checkCombination(arguments);
        return arguments;
    }

    /** @return a number that tells this run of the program from every other, never 0 */
    int64_t createInstanceID() {
        std::random_device device;
        std::uniform_int_distribution<int64_t> distribution(1);
        return distribution(device);
    }

    wpi::nt::PubSubOptions createEveryValueOptions() {
        // Every value is sent, in order and without delay, even when two are the same: each batch and each result counts.
        wpi::nt::PubSubOptions options;
        options.sendAll = true;
        options.keepDuplicates = true;
        options.pollStorage = protocol::POLL_STORAGE;
        options.periodic = protocol::SEND_PERIOD_SECONDS;
        return options;
    }

    /** The localizer's six topics, and the wake-up for a message on any of the three the program reads. */
    struct Topics {
        Topics(wpi::nt::NetworkTableInstance instance, const std::string &prefix, const wpi::nt::PubSubOptions &options = createEveryValueOptions())
                : starts(instance.GetRawTopic(prefix + protocol::START_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options)),
                  batches(instance.GetRawTopic(prefix + protocol::BATCH_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options)),
                  requests(instance.GetRawTopic(prefix + protocol::REQUEST_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options)),
                  results(instance.GetRawTopic(prefix + protocol::RESULT_TOPIC).Publish(protocol::TYPE_STRING, options)),
                  responses(instance.GetRawTopic(prefix + protocol::RESPONSE_TOPIC).Publish(protocol::TYPE_STRING, options)),
                  states(instance.GetRawTopic(prefix + protocol::STATE_TOPIC).Publish(protocol::TYPE_STRING)),
                  messageArrival(instance) {
            messageArrival.AddListener(starts, wpi::nt::EventFlags::VALUE_ALL);
            messageArrival.AddListener(batches, wpi::nt::EventFlags::VALUE_ALL);
            messageArrival.AddListener(requests, wpi::nt::EventFlags::VALUE_ALL);
        }

        /** Waits until a message came, or the time is over. */
        void waitForMessage(std::chrono::duration<double> timeout) {
            if (timeout.count() > 0) {
                bool hasTimedOut = false;
                wpi::util::WaitForObject(messageArrival.GetHandle(), timeout.count(), &hasTimedOut);
            }
            // The arrivals are only the wake-up; the messages are read from the subscribers, which keep every one.
            messageArrival.ReadQueue();
        }

        wpi::nt::RawSubscriber starts, batches, requests;
        wpi::nt::RawPublisher results, responses, states;
        wpi::nt::NetworkTableListenerPoller messageArrival;
    };

    void publish(wpi::nt::RawPublisher &publisher, const std::vector<uint8_t> &message) {
        publisher.Set(std::span<const uint8_t>(message.data(), message.size()));
    }

    void logSession(const CoprocessorProgram &program) {
        if (!program.getStartError().empty())
            std::cout << "could not start a localizer: " << program.getStartError() << std::endl;
        else if (program.getSessionID() != 0)
            std::cout << "started session " << program.getSessionID() << std::endl;
    }

    /** Hands the messages that came to the program, and publishes what it gives. */
    class Server {
    public:
        Server(wpi::nt::NetworkTableInstance instance, CoprocessorProgram &program, Topics &topics)
                : instance(instance), program(program), topics(topics) {
        }

        /** Serves every message that came, and then waits for the next, or until the state is due. */
        void serveMessages() {
            // Starts first: a batch of a new session that arrives in the same round then finds its localizer.
            serveStarts();
            for (const auto &value : topics.batches.ReadQueue()) {
                serve([&](CoprocessorProgram::Output &output) { program.receiveBatch(value.value, output); });
                // A start that came meanwhile ends the session of the batches still to serve, so it does not wait for them.
                serveStarts();
            }
            for (const auto &value : topics.requests.ReadQueue())
                serve([&](CoprocessorProgram::Output &output) { program.receiveRequest(value.value, output); });
            publishStateWhenDue(false);
            topics.waitForMessage(nextStateTime - std::chrono::steady_clock::now());
        }

    private:
        void serveStarts() {
            for (const auto &value : topics.starts.ReadQueue())
                serve([&](CoprocessorProgram::Output &output) { program.receiveStart(value.value, output); });
        }

        /** Publishes one message's answers before the next message is read, so a backlog does not hold back results or the heartbeat. */
        template<typename Receive>
        void serve(const Receive &receive) {
            CoprocessorProgram::Output output;
            receive(output);
            for (const std::vector<uint8_t> &result : output.results)
                publish(topics.results, result);
            for (const std::vector<uint8_t> &response : output.responses)
                publish(topics.responses, response);
            if (output.hasStateChanged)
                logSession(program);
            publishStateWhenDue(output.hasStateChanged);
            // Answers leave now, not at NetworkTables' next periodic send.
            if (!output.results.empty() || !output.responses.empty() || output.hasStateChanged)
                instance.Flush();
        }

        void publishStateWhenDue(bool hasStateChanged) {
            const auto now = std::chrono::steady_clock::now();
            if (!hasStateChanged && now < nextStateTime)
                return;
            publish(topics.states, program.createNextState());
            nextStateTime = now + STATE_PERIOD;
        }

        wpi::nt::NetworkTableInstance instance;
        CoprocessorProgram &program;
        Topics &topics;
        std::chrono::steady_clock::time_point nextStateTime = std::chrono::steady_clock::now();
    };

    void connect(wpi::nt::NetworkTableInstance instance, const Arguments &arguments) {
        instance.StartClient("gtsamlocalizer-coprocessor");
        if (arguments.team.has_value())
            instance.SetServerTeam(std::to_string(arguments.team.value()));
        else
            instance.SetServer(arguments.server.value(), static_cast<unsigned int>(arguments.port.value_or(0)));
    }

    [[noreturn]] void serve(const Arguments &arguments) {
        wpi::nt::NetworkTableInstance instance = wpi::nt::NetworkTableInstance::Create();
        connect(instance, arguments);
        const std::string prefix = protocol::TOPIC_PREFIX + arguments.name + "/";
        Topics topics(instance, prefix);
        std::cout << "gtsamlocalizer-coprocessor " << LIBRARY_VERSION << ": serving " << prefix << " for "
                  << (arguments.team.has_value() ? "team " + std::to_string(arguments.team.value()) : arguments.server.value()) << std::endl;

        CoprocessorProgram program(createInstanceID(), arguments.isFaultInjectionAllowed);
        Server server(instance, program, topics);
        bool wasConnected = false;
        while (true) {
            const bool isConnected = instance.IsConnected();
            if (isConnected != wasConnected)
                std::cout << (isConnected ? "connected to the robot" : "lost the robot; waiting for it") << std::endl;
            wasConnected = isConnected;
            server.serveMessages();
        }
    }
}

int main(int argumentCount, char **argumentValues) {
    try {
        const Arguments arguments = parseArguments(argumentCount, argumentValues);
        if (arguments.isHelpRequested) {
            std::cout << HELP;
            return EXIT_SUCCESS;
        }
        if (arguments.isVersionRequested) {
            std::cout << LIBRARY_VERSION << std::endl;
            return EXIT_SUCCESS;
        }
        serve(arguments);
    } catch (const UsageError &error) {
        std::cerr << "gtsamlocalizer-coprocessor: " << error.what() << "\nRun it with --help for its options." << std::endl;
        return WRONG_USAGE_EXIT_CODE;
    } catch (const std::exception &exception) {
        std::cerr << "gtsamlocalizer-coprocessor: stopped by an error: " << exception.what() << std::endl;
        return EXIT_FAILURE;
    }
}
