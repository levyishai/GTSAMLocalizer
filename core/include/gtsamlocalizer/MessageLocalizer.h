/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapState.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * A localizer that takes and gives WireFormat messages, as the JNI library and the coprocessor program both offer it. Nothing it does
     * throws: a batch that cannot be read, or a failure inside the solver, gives a FAULT result, and after a failure inside the solver the
     * localizer stays faulted. A call that cannot even build its answer gives an empty one.
     * <p>
     * It is not thread-safe; its callers serialize their calls.
     */
    class MessageLocalizer {
    public:
        /**
         * @param configMessage a config message
         * @param mapMessage    a map message, or empty for no map; a map that cannot be read gives a warning, and the localizer starts
         *                      from the config's layout
         * @param errorMessage  set to why the config message could not be read, when it could not
         * @return the localizer, or nothing when the config message cannot be read; an invalid config gives a localizer in FAULT
         */
        static std::unique_ptr<MessageLocalizer> create(const std::vector<uint8_t> &configMessage, const std::vector<uint8_t> &mapMessage,
                                                        std::string &errorMessage);

        /** @return the batch's result message */
        std::vector<uint8_t> process(const std::vector<uint8_t> &batchMessage);

        /** @return the map as a map file's text, or an empty text when faulted */
        std::string exportMap() const;

        /** @return the map's tags as WPILib AprilTagFieldLayout JSON, or an empty text when faulted */
        std::string exportLayoutJson() const;

        /** @return every quantity's start value, estimate and standard deviations as JSON, or an empty text when faulted */
        std::string exportCalibrationJson() const;

        /** @return a result message that holds only the estimation report now, whatever the report interval; an empty report when faulted */
        std::vector<uint8_t> createEstimationReport() const;

        /** @return the warnings about the config and the map, one per line */
        std::string getWarnings() const;

        /** For tests: the next batch fails inside the solver, which must give a FAULT result. */
        void injectFault();

    private:
        MessageLocalizer(const LocalizerConfig &config, const std::optional<MapState> &map, std::vector<std::string> mapWarnings);

        bool isFaulted() const;

        void latchSolverFault(const std::string &message);

        Localizer localizer;
        /** The map the localizer started from, which the calibration export compares with. */
        const MapState startMap;
        const double fieldLengthMeters;
        const double fieldWidthMeters;
        std::vector<std::string> warnings;
        bool shouldFailNextProcess = false;
        /** Latched when the solver throws, so every later result is faulted too. */
        bool hasSolverThrown = false;
        std::string solverFaultMessage;
    };
}
