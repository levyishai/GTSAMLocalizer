#pragma once

#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapState.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * A localizer that takes and gives WireFormat messages, as the JNI library and the coprocessor program both offer it. Nothing it does
     * throws: a message that cannot be read, or a failure inside the solver, gives a FAULT result, and the localizer stays faulted.
     * <p>
     * It is not thread-safe; its callers serialize their calls.
     */
    class MessageLocalizer {
    public:
        /**
         * @param configMessage a config message
         * @param mapMessage    a map message, or empty for no map; a map that cannot be read gives a warning, and the config's layout
         * @return the localizer, or nothing when the config message cannot be read; an invalid config gives a localizer in FAULT
         */
        static std::unique_ptr<MessageLocalizer> create(const std::vector<uint8_t> &configMessage, const std::vector<uint8_t> &mapMessage);

        /** @return the batch's result message */
        std::vector<uint8_t> process(const std::vector<uint8_t> &batchMessage);

        /** @return the map as a map file's text, or an empty text when faulted */
        std::string exportMap() const;

        /** @return the map's tags as WPILib AprilTagFieldLayout JSON, or an empty text when faulted */
        std::string exportLayoutJson() const;

        /** @return every quantity's start value, estimate and standard deviations as JSON, or an empty text when faulted */
        std::string exportCalibrationJson() const;

        /** @return a result message that holds only the estimation report now, whatever the report interval */
        std::vector<uint8_t> createEstimationReport() const;

        /** @return the warnings about the config and the map, one per line */
        std::string getWarnings() const;

        /** For tests: the next batch fails inside the solver, which must give a FAULT result. */
        void injectNativeFault();

    private:
        MessageLocalizer() = default;

        bool isFaulted() const;

        std::unique_ptr<Localizer> localizer;
        /** The map the localizer started from, which the calibration export compares with. */
        MapState startMap;
        double fieldLengthMeters = 0;
        double fieldWidthMeters = 0;
        std::vector<std::string> warnings;
        bool shouldFailNextProcess = false;
        /** Latched when the solver throws, so every later result is faulted too. */
        bool isNativeFaulted = false;
        std::string nativeFaultMessage;
    };
}
