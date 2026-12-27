// The coprocessor program: runs the localizer for robot code over NetworkTables, as a service on a coprocessor such as a Rubik Pi 3.
// Robot code's GTSAMCoprocessorRunner sends each cycle's batch; the program answers with its result. Everything else is in
// CoprocessorProgram, which is the same code the library's tests run.

#include "gtsamlocalizer/CoprocessorProgram.h"
#include "gtsamlocalizer/CoprocessorProtocol.h"
#include "gtsamlocalizer/Version.h"

#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace {
    using namespace gtsamlocalizer;
    namespace protocol = gtsamlocalizer::CoprocessorProtocol;

    /** How often the state is published, so robot code can tell the program is alive. */
    constexpr std::chrono::milliseconds STATE_PERIOD{200};
    /** How long the loop sleeps when no message came. */
    constexpr std::chrono::milliseconds IDLE_SLEEP{1};

    constexpr const char *HELP = R"(gtsamlocalizer-coprocessor: runs GTSAMLocalizer for robot code, over NetworkTables

Usage: gtsamlocalizer-coprocessor --team <number> [--name <name>]
       gtsamlocalizer-coprocessor --server <address> [--port <port>] [--name <name>]

  --team <number>     Connects to the robot of this team number, as WPILib does (10.TE.AM.2, roboRIO-<team>-FRC.local, ...).
  --server <address>  Connects to the NetworkTables server at this address instead, such as 127.0.0.1 for a simulated robot.
  --port <port>       The server's NetworkTables port, with --server (default: NetworkTables' own, 5810).
  --name <name>       The localizer's name, as robot code gives it to GTSAMCoprocessorRunner (default: localizer).

It runs until it is stopped. Run it as a service, so it starts with the coprocessor and restarts after a failure.
)";

    struct Arguments {
        std::optional<int> team;
        std::optional<std::string> server;
        unsigned int port = 0;
        std::string name = "localizer";
    };

    std::optional<Arguments> parseArguments(int argumentCount, char **argumentValues) {
        Arguments arguments;
        for (int i = 1; i < argumentCount; i++) {
            const std::string argument = argumentValues[i];
            const bool hasValue = i + 1 < argumentCount;
            if (argument == "--team" && hasValue) {
                try {
                    arguments.team = std::stoi(argumentValues[++i]);
                } catch (const std::exception &) {
                    return std::nullopt;
                }
            } else if (argument == "--server" && hasValue) {
                arguments.server = argumentValues[++i];
            } else if (argument == "--port" && hasValue) {
                try {
                    arguments.port = static_cast<unsigned int>(std::stoul(argumentValues[++i]));
                } catch (const std::exception &) {
                    return std::nullopt;
                }
            } else if (argument == "--name" && hasValue) {
                arguments.name = argumentValues[++i];
            } else {
                return std::nullopt;
            }
        }
        if (arguments.team.has_value() == arguments.server.has_value())
            return std::nullopt;
        return arguments;
    }

    nt::PubSubOptions createOptions() {
        // Every value is sent, in order, even when two are the same: each batch and each result counts.
        nt::PubSubOptions options;
        options.sendAll = true;
        options.keepDuplicates = true;
        options.pollStorage = 1024;
        return options;
    }

    void publishAll(nt::RawPublisher &publisher, const std::vector<std::vector<uint8_t>> &messages) {
        for (const std::vector<uint8_t> &message : messages)
            publisher.Set(std::span<const uint8_t>(message.data(), message.size()));
    }
}

int main(int argumentCount, char **argumentValues) {
    const std::optional<Arguments> arguments = parseArguments(argumentCount, argumentValues);
    if (!arguments.has_value()) {
        std::cerr << HELP;
        return 2;
    }
    nt::NetworkTableInstance instance = nt::NetworkTableInstance::Create();
    instance.StartClient4("gtsamlocalizer-coprocessor");
    if (arguments->team.has_value())
        instance.SetServerTeam(static_cast<unsigned int>(arguments->team.value()));
    else
        instance.SetServer(arguments->server.value(), arguments->port);

    const std::string prefix = "/GTSAMLocalizer/" + arguments->name + "/";
    const nt::PubSubOptions options = createOptions();
    nt::RawSubscriber starts = instance.GetRawTopic(prefix + protocol::START_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options);
    nt::RawSubscriber batches = instance.GetRawTopic(prefix + protocol::BATCH_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options);
    nt::RawSubscriber requests = instance.GetRawTopic(prefix + protocol::REQUEST_TOPIC).Subscribe(protocol::TYPE_STRING, {}, options);
    nt::RawPublisher results = instance.GetRawTopic(prefix + protocol::RESULT_TOPIC).Publish(protocol::TYPE_STRING, options);
    nt::RawPublisher responses = instance.GetRawTopic(prefix + protocol::RESPONSE_TOPIC).Publish(protocol::TYPE_STRING, options);
    nt::RawPublisher states = instance.GetRawTopic(prefix + protocol::STATE_TOPIC).Publish(protocol::TYPE_STRING);

    std::cout << "gtsamlocalizer-coprocessor " << LIBRARY_VERSION << ": serving " << prefix << " for "
              << (arguments->team.has_value() ? "team " + std::to_string(arguments->team.value()) : arguments->server.value()) << std::endl;
    CoprocessorProgram program;
    bool wasConnected = false;
    auto nextStateTime = std::chrono::steady_clock::now();
    while (true) {
        const bool isConnected = instance.IsConnected();
        if (isConnected != wasConnected)
            std::cout << (isConnected ? "connected to the robot" : "lost the robot; waiting for it") << std::endl;
        wasConnected = isConnected;

        CoprocessorProgram::Output output;
        const int64_t previousSession = program.getSessionID();
        // Starts first: a batch of a new session that arrives in the same loop then finds its localizer.
        for (const auto &value : starts.ReadQueue())
            program.receiveStart(value.value, output);
        for (const auto &value : batches.ReadQueue())
            program.receiveBatch(value.value, output);
        for (const auto &value : requests.ReadQueue())
            program.receiveRequest(value.value, output);
        if (program.getSessionID() != previousSession)
            std::cout << "started session " << program.getSessionID() << std::endl;

        publishAll(results, output.results);
        publishAll(responses, output.responses);
        const auto now = std::chrono::steady_clock::now();
        if (output.hasStateChanged || now >= nextStateTime) {
            const std::vector<uint8_t> state = program.createState();
            states.Set(std::span<const uint8_t>(state.data(), state.size()));
            nextStateTime = now + STATE_PERIOD;
        }
        if (!output.results.empty() || !output.responses.empty() || output.hasStateChanged)
            instance.Flush();
        else
            std::this_thread::sleep_for(IDLE_SLEEP);
    }
}
