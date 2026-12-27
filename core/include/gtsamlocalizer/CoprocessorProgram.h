#pragma once

#include "gtsamlocalizer/CoprocessorProtocol.h"
#include "gtsamlocalizer/MessageLocalizer.h"

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * What the coprocessor program does with the messages robot code sends, apart from the network: it runs one localizer per session,
     * answers each of the session's batches with its result and each request with the JNI library's answer to the same call. A pure
     * function of the messages, so it is tested without a network.
     */
    class CoprocessorProgram {
    public:
        /** The messages to publish after one received message. */
        struct Output {
            std::vector<std::vector<uint8_t>> results;
            std::vector<std::vector<uint8_t>> responses;
            /** Whether the session or its error changed, so the state should be published now rather than at the next heartbeat. */
            bool hasStateChanged = false;
        };

        /**
         * Starts the message's session with a new localizer, then solves the batches of that session that came before it. The session
         * already running is ignored, as NetworkTables sends a topic's newest value again on every reconnect.
         */
        void receiveStart(const std::vector<uint8_t> &message, Output &output);

        /**
         * Solves a batch of the running session. A batch of another session is kept for a while, in case its Start is still on the way:
         * NetworkTables keeps each topic's values in order, but not one topic's against another's.
         */
        void receiveBatch(const std::vector<uint8_t> &message, Output &output);

        /** Answers a request of the running session; another session's request is ignored, and robot code gives up on it. */
        void receiveRequest(const std::vector<uint8_t> &message, Output &output);

        /** @return the state message, with the next heartbeat */
        std::vector<uint8_t> createState();

        int64_t getSessionID() const;

    private:
        void solve(const CoprocessorProtocol::Batch &batch, Output &output);

        int64_t sessionID = 0;
        std::unique_ptr<MessageLocalizer> localizer;
        std::string startError;
        int64_t heartbeat = 0;
        std::deque<CoprocessorProtocol::Batch> earlyBatches;
    };
}
