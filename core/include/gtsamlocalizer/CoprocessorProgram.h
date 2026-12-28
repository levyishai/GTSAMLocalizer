/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/CoprocessorProtocol.h"
#include "gtsamlocalizer/MessageLocalizer.h"

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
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
         * @param instanceID              a number that tells this run of the program from every other, not 0: a random one
         * @param isFaultInjectionAllowed whether the test request that makes the solver fail is honored; off outside the library's tests,
         *                                where any NetworkTables client could otherwise fault the localizer
         */
        explicit CoprocessorProgram(int64_t instanceID, bool isFaultInjectionAllowed = false);

        /**
         * Starts the message's session with a new localizer, then solves the batches of that session that came before it. The session
         * already running is ignored, as NetworkTables sends a topic's newest value again on every reconnect. A Start that cannot be read
         * (robot code of another format version wrote it) ends the running session, and the state says why.
         */
        void receiveStart(const std::vector<uint8_t> &message, Output &output);

        /**
         * Solves a batch of the running session. A batch of another session is kept for a while, in case its Start is still on the way:
         * NetworkTables keeps each topic's values in order, but not one topic's against another's.
         */
        void receiveBatch(const std::vector<uint8_t> &message, Output &output);

        /** Answers a request of the running session; another session's request is ignored, and robot code gives up on it. */
        void receiveRequest(const std::vector<uint8_t> &message, Output &output);

        /** @return the next state message: each call counts one heartbeat */
        std::vector<uint8_t> createNextState();

        /** @return the running session, or 0 for none */
        int64_t getSessionID() const;

        /** @return why the newest Start could not start a session, or an empty text */
        const std::string &getStartError() const;

    private:
        void refuseStart(const std::vector<uint8_t> &message, Output &output);

        void solveEarlyBatches(Output &output);

        /** Solves a batch of the running session, unless it is the last one again, as NetworkTables may send it after a reconnect. */
        void solve(const CoprocessorProtocol::Batch &batch, Output &output);

        /** @return the request's answer, or nothing for a request that is refused */
        std::optional<std::vector<uint8_t>> answer(CoprocessorProtocol::RequestKind kind);

        const int64_t instanceID;
        const bool isFaultInjectionAllowed;
        int64_t sessionID = 0;
        std::unique_ptr<MessageLocalizer> localizer;
        std::vector<uint8_t> lastBatchMessage;
        std::string startError;
        int64_t heartbeat = 0;
        std::deque<CoprocessorProtocol::Batch> earlyBatches;
    };
}
