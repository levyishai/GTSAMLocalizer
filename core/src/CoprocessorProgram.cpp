#include "gtsamlocalizer/CoprocessorProgram.h"

#include "gtsamlocalizer/Version.h"

namespace gtsamlocalizer {
    namespace {
        /** How many batches of a session not started yet are kept: ten seconds of cycles at 50 Hz. */
        constexpr size_t MAXIMUM_EARLY_BATCHES = 500;

        std::vector<uint8_t> toBytes(const std::string &text) {
            return std::vector<uint8_t>(text.begin(), text.end());
        }
    }

    void CoprocessorProgram::receiveStart(const std::vector<uint8_t> &message, Output &output) {
        const std::optional<CoprocessorProtocol::Start> start = CoprocessorProtocol::decodeStart(message);
        if (!start.has_value() || start->sessionID == 0 || start->sessionID == sessionID)
            return;
        sessionID = start->sessionID;
        localizer = MessageLocalizer::create(start->configMessage, start->mapMessage);
        startError = localizer == nullptr ? "The config message could not be read; check that the robot and the coprocessor run the same "
                                            "library version" : "";
        output.hasStateChanged = true;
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
        if (localizer == nullptr)
            return;
        CoprocessorProtocol::Result result;
        result.sessionID = sessionID;
        result.resultMessage = localizer->process(batch.batchMessage);
        output.results.push_back(CoprocessorProtocol::encode(result));
    }

    void CoprocessorProgram::receiveRequest(const std::vector<uint8_t> &message, Output &output) {
        const std::optional<CoprocessorProtocol::Request> request = CoprocessorProtocol::decodeRequest(message);
        if (!request.has_value() || request->sessionID != sessionID || localizer == nullptr)
            return;
        CoprocessorProtocol::Response response;
        response.sessionID = sessionID;
        response.requestID = request->requestID;
        response.kind = request->kind;
        switch (request->kind) {
            case CoprocessorProtocol::RequestKind::EXPORT_MAP:
                response.payload = toBytes(localizer->exportMap());
                break;
            case CoprocessorProtocol::RequestKind::EXPORT_LAYOUT_JSON:
                response.payload = toBytes(localizer->exportLayoutJson());
                break;
            case CoprocessorProtocol::RequestKind::EXPORT_CALIBRATION_JSON:
                response.payload = toBytes(localizer->exportCalibrationJson());
                break;
            case CoprocessorProtocol::RequestKind::ESTIMATION_REPORT:
                response.payload = localizer->createEstimationReport();
                break;
            case CoprocessorProtocol::RequestKind::WARNINGS:
                response.payload = toBytes(localizer->getWarnings());
                break;
            case CoprocessorProtocol::RequestKind::INJECT_FAULT:
                localizer->injectNativeFault();
                break;
        }
        output.responses.push_back(CoprocessorProtocol::encode(response));
    }

    std::vector<uint8_t> CoprocessorProgram::createState() {
        CoprocessorProtocol::State state;
        state.sessionID = sessionID;
        state.heartbeat = ++heartbeat;
        state.libraryVersion = LIBRARY_VERSION;
        state.startError = startError;
        return CoprocessorProtocol::encode(state);
    }

    int64_t CoprocessorProgram::getSessionID() const {
        return sessionID;
    }
}
