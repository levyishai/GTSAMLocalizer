/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/CoprocessorProgram.h"

#include "gtsamlocalizer/Version.h"

namespace gtsamlocalizer {
    namespace {
        /**
         * How many batches of sessions that are not running are kept. Session IDs are random, so a batch of a session that already ended
         * cannot be told from one whose Start is still on the way: both are kept, the oldest dropped first, and all are dropped at the next
         * Start.
         */
        constexpr size_t MAXIMUM_EARLY_BATCHES = 500;

        std::vector<uint8_t> toBytes(const std::string &text) {
            return std::vector<uint8_t>(text.begin(), text.end());
        }

        std::string describeUnreadableStart(const std::vector<uint8_t> &message) {
            const std::optional<uint8_t> formatVersion = CoprocessorProtocol::readStartFormatVersion(message);
            if (formatVersion.has_value() && formatVersion.value() != CoprocessorProtocol::FORMAT_VERSION)
                return "Robot code's start message has format version " + std::to_string(formatVersion.value()) + ", and this program (" +
                       LIBRARY_VERSION + ") reads version " + std::to_string(CoprocessorProtocol::FORMAT_VERSION) +
                       "; install the same library version on the robot and the coprocessor";
            return "Robot code's start message could not be read";
        }
    }

    CoprocessorProgram::CoprocessorProgram(int64_t instanceID, bool isFaultInjectionAllowed)
            : instanceID(instanceID), isFaultInjectionAllowed(isFaultInjectionAllowed) {
    }

    void CoprocessorProgram::receiveStart(const std::vector<uint8_t> &message, Output &output) {
        const std::optional<CoprocessorProtocol::Start> start = CoprocessorProtocol::decodeStart(message);
        if (!start.has_value()) {
            refuseStart(message, output);
            return;
        }
        if (start->sessionID == 0 || start->sessionID == sessionID)
            return;
        sessionID = start->sessionID;
        lastBatchMessage.clear();
        std::string errorMessage;
        localizer = MessageLocalizer::create(start->configMessage, start->mapMessage, errorMessage);
        startError = localizer == nullptr ? "The config message could not be read: " + errorMessage : "";
        output.hasStateChanged = true;
        solveEarlyBatches(output);
    }

    void CoprocessorProgram::refuseStart(const std::vector<uint8_t> &message, Output &output) {
        const std::string error = describeUnreadableStart(message);
        if (sessionID == 0 && error == startError)
            return;
        // Robot code asked for a localizer this program cannot give, so the one before must not go on answering.
        sessionID = 0;
        localizer.reset();
        startError = error;
        output.hasStateChanged = true;
    }

    void CoprocessorProgram::solveEarlyBatches(Output &output) {
        std::deque<CoprocessorProtocol::Batch> waiting;
        waiting.swap(earlyBatches);
        for (const CoprocessorProtocol::Batch &batch : waiting)
            if (batch.sessionID == sessionID)
                solve(batch, output);
    }

    void CoprocessorProgram::receiveBatch(const std::vector<uint8_t> &message, Output &output) {
        std::optional<CoprocessorProtocol::Batch> batch = CoprocessorProtocol::decodeBatch(message);
        if (!batch.has_value())
            return;
        if (batch->sessionID == sessionID) {
            solve(batch.value(), output);
            return;
        }
        earlyBatches.push_back(std::move(batch.value()));
        if (earlyBatches.size() > MAXIMUM_EARLY_BATCHES)
            earlyBatches.pop_front();
    }

    void CoprocessorProgram::solve(const CoprocessorProtocol::Batch &batch, Output &output) {
        if (localizer == nullptr || batch.batchMessage == lastBatchMessage)
            return;
        lastBatchMessage = batch.batchMessage;
        CoprocessorProtocol::Result result;
        result.sessionID = sessionID;
        result.resultMessage = localizer->process(batch.batchMessage);
        output.results.push_back(CoprocessorProtocol::encode(result));
    }

    void CoprocessorProgram::receiveRequest(const std::vector<uint8_t> &message, Output &output) {
        const std::optional<CoprocessorProtocol::Request> request = CoprocessorProtocol::decodeRequest(message);
        if (!request.has_value() || request->sessionID != sessionID || localizer == nullptr)
            return;
        std::optional<std::vector<uint8_t>> payload = answer(request->kind);
        if (!payload.has_value())
            return;
        CoprocessorProtocol::Response response;
        response.sessionID = sessionID;
        response.requestID = request->requestID;
        response.kind = request->kind;
        response.payload = std::move(payload.value());
        output.responses.push_back(CoprocessorProtocol::encode(response));
    }

    std::optional<std::vector<uint8_t>> CoprocessorProgram::answer(CoprocessorProtocol::RequestKind kind) {
        switch (kind) {
            case CoprocessorProtocol::RequestKind::EXPORT_MAP:
                return toBytes(localizer->exportMap());
            case CoprocessorProtocol::RequestKind::EXPORT_LAYOUT_JSON:
                return toBytes(localizer->exportLayoutJson());
            case CoprocessorProtocol::RequestKind::EXPORT_CALIBRATION_JSON:
                return toBytes(localizer->exportCalibrationJson());
            case CoprocessorProtocol::RequestKind::ESTIMATION_REPORT:
                return localizer->createEstimationReport();
            case CoprocessorProtocol::RequestKind::WARNINGS:
                return toBytes(localizer->getWarnings());
            case CoprocessorProtocol::RequestKind::INJECT_FAULT:
                if (!isFaultInjectionAllowed)
                    return std::nullopt;
                localizer->injectFault();
                return std::vector<uint8_t>();
        }
        return std::nullopt;
    }

    std::vector<uint8_t> CoprocessorProgram::createNextState() {
        CoprocessorProtocol::State state;
        state.libraryVersion = LIBRARY_VERSION;
        state.instanceID = instanceID;
        state.sessionID = sessionID;
        state.heartbeat = ++heartbeat;
        state.startError = startError;
        return CoprocessorProtocol::encode(state);
    }

    int64_t CoprocessorProgram::getSessionID() const {
        return sessionID;
    }

    const std::string &CoprocessorProgram::getStartError() const {
        return startError;
    }
}
