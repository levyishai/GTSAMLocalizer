#include "CommandLine.h"

#include "SegmentRun.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <regex>
#include <set>

namespace gtsamlocalizer::tools {
    namespace {
        const std::vector<Command> CALIBRATION_COMMANDS = {Command::ODOMETRY, Command::CAMERAS, Command::ROBOT, Command::TAGS, Command::ALL};

        const std::map<std::string, Command> COMMAND_NAMES = {
                {"odometry", Command::ODOMETRY}, {"swerve", Command::SWERVE}, {"cameras", Command::CAMERAS}, {"robot", Command::ROBOT},
                {"tags", Command::TAGS}, {"all", Command::ALL}, {"benchmark", Command::BENCHMARK}, {"inspect", Command::INSPECT}
        };

        /** One option: which commands take it, and how its value is read into the options. */
        struct OptionSpecification {
            std::vector<Command> commands;
            /** Reads the value, or for a flag without a value an empty one, and returns an error message or an empty string. */
            std::function<std::string(const std::string &value, Options &options)> apply;
            bool hasValue = true;
        };

        std::vector<Command> join(std::vector<Command> first, const std::vector<Command> &second) {
            first.insert(first.end(), second.begin(), second.end());
            return first;
        }

        /**
         * @return the number, written in decimal (not hexadecimal, as std::stod would also take, nor inf or nan), or nothing
         */
        std::optional<double> parseNumber(const std::string &text) {
            static const std::regex DECIMAL(R"([+-]?(\d+(\.\d*)?|\.\d+)([eE][+-]?\d+)?)");
            if (!std::regex_match(text, DECIMAL))
                return std::nullopt;
            try {
                const double value = std::stod(text);
                if (std::isfinite(value))
                    return value;
            } catch (const std::logic_error &) {
            }
            return std::nullopt;
        }

        bool matchesPattern(const std::string &name, const std::string &pattern) {
            const auto isSame = [](char first, char second) {
#if defined(_WIN32)
                return std::tolower(static_cast<unsigned char>(first)) == std::tolower(static_cast<unsigned char>(second));
#else
                return first == second;
#endif
            };
            size_t nameIndex = 0, patternIndex = 0, starIndex = std::string::npos, starNameIndex = 0;
            while (nameIndex < name.size()) {
                if (patternIndex < pattern.size() && (pattern[patternIndex] == '?' || isSame(pattern[patternIndex], name[nameIndex]))) {
                    nameIndex++;
                    patternIndex++;
                } else if (patternIndex < pattern.size() && pattern[patternIndex] == '*') {
                    starIndex = patternIndex++;
                    starNameIndex = nameIndex;
                } else if (starIndex != std::string::npos) {
                    patternIndex = starIndex + 1;
                    nameIndex = ++starNameIndex;
                } else {
                    return false;
                }
            }
            while (patternIndex < pattern.size() && pattern[patternIndex] == '*')
                patternIndex++;
            return patternIndex == pattern.size();
        }

        /**
         * @return whether the entry is a file; one that cannot be looked at, such as a link that leads to itself, is not
         */
        bool isRegularFile(const std::filesystem::directory_entry &entry) {
            std::error_code error;
            return entry.is_regular_file(error);
        }

        /**
         * @return the files a batch file argument names: itself, or with * or ? in its name, every matching file of its folder, in order
         */
        std::optional<std::vector<std::string>> expandBatchFile(const std::string &argument, std::string &errorMessage) {
            const std::filesystem::path path(argument);
            const std::string pattern = path.filename().string();
            if (pattern.find_first_of("*?") == std::string::npos)
                return std::vector<std::string>{argument};
            if (path.parent_path().string().find_first_of("*?") != std::string::npos) {
                errorMessage = "Only a file name may have * or ?, not its folder: " + argument;
                return std::nullopt;
            }
            const std::filesystem::path directory = path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
            std::vector<std::string> files;
            std::error_code error;
            for (std::filesystem::directory_iterator entry(directory, error), end; !error && entry != end; entry.increment(error))
                if (matchesPattern(entry->path().filename().string(), pattern) && isRegularFile(*entry))
                    files.push_back((path.has_parent_path() ? directory / entry->path().filename() : entry->path().filename()).string());
            if (files.empty()) {
                errorMessage = "No file matches " + argument;
                return std::nullopt;
            }
            std::sort(files.begin(), files.end());
            return files;
        }

        std::function<std::string(const std::string &, Options &)> readPositiveNumber(std::optional<double> Options::*field) {
            return [field](const std::string &value, Options &options) -> std::string {
                const std::optional<double> number = parseNumber(value);
                if (!number.has_value() || number.value() <= 0)
                    return "must be a number above zero";
                options.*field = number;
                return "";
            };
        }

        std::function<std::string(const std::string &, Options &)> readNumber(std::optional<double> Options::*field) {
            return [field](const std::string &value, Options &options) -> std::string {
                const std::optional<double> number = parseNumber(value);
                if (!number.has_value())
                    return "must be a number";
                options.*field = number;
                return "";
            };
        }

        std::function<std::string(const std::string &, Options &)> setFlag(bool Options::*field) {
            return [field](const std::string &, Options &options) -> std::string {
                options.*field = true;
                return "";
            };
        }

        const std::map<std::string, OptionSpecification> &getOptionSpecifications() {
            static const std::vector<Command> solvingCommands = join(CALIBRATION_COMMANDS, {Command::BENCHMARK});
            static const std::map<std::string, OptionSpecification> specifications = {
                    {"output", {join(CALIBRATION_COMMANDS, {Command::BENCHMARK, Command::SWERVE}), [](const std::string &value, Options &options) {
                        options.outputDirectory = value;
                        return std::string();
                    }}},
                    {"priors", {solvingCommands, [](const std::string &value, Options &options) {
                        options.priorsFiles.push_back(value);
                        return std::string();
                    }}},
                    {"apply", {solvingCommands, [](const std::string &value, Options &options) {
                        options.applyFiles.push_back(value);
                        return std::string();
                    }}},
                    {"lag", {solvingCommands, readPositiveNumber(&Options::lagSeconds)}},
                    {"maximum-tag-distance", {join(solvingCommands, {Command::INSPECT}), readPositiveNumber(&Options::maximumTagDistanceMeters)}},
                    {"allow-tilting", {CALIBRATION_COMMANDS, setFlag(&Options::isTiltingAllowed), false}},
                    {"tag", {{Command::CAMERAS, Command::ROBOT, Command::TAGS, Command::ALL}, [](const std::string &value, Options &options) {
                        const std::optional<double> number = parseNumber(value);
                        if (!number.has_value() || number.value() != std::floor(number.value()) || std::abs(number.value()) > 1e6)
                            return std::string("must be a tag ID");
                        options.tagID = static_cast<int>(number.value());
                        return std::string();
                    }}},
                    {"tag-height", {{Command::CAMERAS, Command::ROBOT, Command::ALL}, readNumber(&Options::tagHeightMeters)}},
                    {"tag-roll", {{Command::CAMERAS, Command::ROBOT, Command::ALL}, readNumber(&Options::tagRollDegrees)}},
                    {"tag-pitch", {{Command::CAMERAS, Command::ROBOT, Command::ALL}, readNumber(&Options::tagPitchDegrees)}},
                    {"refine-intrinsics", {{Command::CAMERAS, Command::ROBOT, Command::ALL}, setFlag(&Options::shouldRefineIntrinsics), false}},
                    {"ignore-other-tags", {{Command::CAMERAS, Command::ROBOT}, setFlag(&Options::shouldIgnoreOtherTags), false}},
                    {"keep-time-offsets", {{Command::CAMERAS, Command::ROBOT, Command::ALL}, setFlag(&Options::shouldKeepTimeOffsets), false}},
                    {"fit-noise", {{Command::ODOMETRY, Command::ROBOT}, setFlag(&Options::shouldFitNoise), false}},
                    {"gauge", {{Command::TAGS, Command::ALL}, [](const std::string &value, Options &options) {
                        if (value == "average")
                            options.gauge = TagGauge::AVERAGE;
                        else if (value == "reference")
                            options.gauge = TagGauge::REFERENCE_TAG;
                        else
                            return std::string("must be average or reference");
                        return std::string();
                    }}},
                    {"hold", {{Command::TAGS, Command::ALL}, [](const std::string &value, Options &options) {
                        if (value == "planar")
                            options.referenceTagHold = ReferenceTagHold::PLANAR_POSE;
                        else if (value == "full")
                            options.referenceTagHold = ReferenceTagHold::FULL_POSE;
                        else
                            return std::string("must be planar or full");
                        return std::string();
                    }}},
                    {"from-scratch", {{Command::ALL}, setFlag(&Options::isFromScratch), false}},
                    {"map", {{Command::TAGS, Command::ALL}, setFlag(&Options::shouldWriteMap), false}}
            };
            return specifications;
        }

        const char *const OVERVIEW_HELP = R"(gtsamcalibrator: offline calibration for the GTSAM localizer

Usage: gtsamcalibrator <command> [options] <batch files...>
       gtsamcalibrator <command> --help
       gtsamcalibrator gui [--port <port>] [--no-browser]
       gtsamcalibrator gui --help

The commands read batch files, which the library's runners write (usually while replaying a log), so they need no robot code and change
nothing in it. A calibration command prints a report and writes its result as JSON; a person reviews the values and puts them into the
robot code.

Calibration commands:
  odometry   The wheel scale (the wheel radius error), from spinning in place, with the gyro as the reference. No camera is needed.
             --fit-noise also fits the odometry noise formula, from logs with tags.
  swerve     Each swerve module's wheel radius relative to the others, and its steering offset, from driving and turning. No camera
             is needed. Optional: its values go into the drivetrain's own constants.
  cameras    The camera mounts and time offsets (and with --refine-intrinsics the lens calibration), against one trusted tag whose height,
             roll and pitch are known.
  robot      odometry, then cameras with its result: the usual calibration of a robot at home, on the same logs.
  tags       The field's tag map, for a calibrated robot, pinned by the average of all tags or by one reference tag.
  all        odometry, cameras and tags, then one joint refinement of everything (or --from-scratch: everything at once).

Other commands:
  benchmark  Runs the batch files through the localizer at full speed and reports the time per cycle and the memory.
  inspect    Lists what a batch file holds: its localizers, cameras, tags, rates, and which inputs a calibration needs are missing.

In the browser:
  gui        Opens the calibrator as a page in the web browser: the same commands as a form, with file pickers, the report as it
             runs and the result files. The page is served on this computer only (127.0.0.1). Opening the calibrator from Windows'
             File Explorer, which gives it no arguments, does the same.

Run gtsamcalibrator <command> --help for a command's options, the logs it needs and what it writes.
)";

        const char *const SHARED_OPTIONS_HELP = R"(
Options for every calibration command:
  --output <directory>         Where the result and the report are written (default: gtsamcalibrator-output in the current directory).
                               Files of the same command already there are replaced. Batch files may be given as patterns, such as
                               logs/*.batches.
  --apply <result.json>        Applies an earlier command's result to the batches before solving, for example the odometry result
                               to cameras, or a robot result to tags. May be given more than once; later files win. The batch files
                               themselves never change.
  --priors <file>              Changes priors and solver settings, by the Java GTSAMLocalizerConfig's field names, for example
                               {"cameras": {"all": {"mountPriorStandardDeviations": {"x": 0.03, ...}}}}. Every standard deviation must
                               be above zero. How the solve is set up is the command's and its flags' (--gauge, --tag, --hold, --lag),
                               so a file that sets those is refused. The report prints the priors the estimates used.
  --lag <seconds>              The smoother's window during the solves (default: each log's whole length, so the batch solve at the
                               end of each solve uses all of it), at least 3 s. A shorter window uses less memory on very long logs.
  --maximum-tag-distance <m>   Leaves out tags estimated, from their size in the image, to be farther than this from their camera.
                               A batch file holds only the tags the robot code passed on, so this can only tighten a cutoff the robot
                               code already has; to loosen it, write the batch file again from the log with the robot code's cutoff
                               raised.
  --allow-tilting              Uses the frames taken while the robot leans, with the gyro's tilt as the log's config has it. Without
                               it, a calibration takes the robot as level, and leaves out the frames taken while it leans by more than
                               3 degrees, and half a second around them: a lean would look like a wrong camera mount.

Every result is checked on logs it was not fitted on when there are several (or on the other half of a single log), and is reported as
confirmed or not confirmed, with the reason. Each value comes with its standard deviation and whether the data tightened it.
)";

        const char *const ODOMETRY_HELP = R"(gtsamcalibrator odometry [options] <batch files...>

Calibrates the wheel scale: how much farther the robot really moves than its wheels report, which a wheel radius error causes. Spinning
in place turns the wheels along known circles, so the yaw the wheels report against the gyro's gives the scale. No camera or tag is
needed, and the robot's own place on the floor does not matter.

The logs: spin the robot in place, several full turns each way (three or more in all), at a steady speed of at least 1 rad/s, ideally
on the carpet the robot drives on. Each stretch of turning in place (at least a quarter turn, moving less than 0.1 m/s) gives its own
scale; steps that drive, collide or set the gyro are left out. The batch files must carry the steps' quality signals
(GTSAMOdometryStepBuilder fills them). The result is confirmed when at least three stretches, both ways, agree.

Result (odometry.json): the odometry scale, with its standard deviation, the number of turns behind it, and the wheel radius factor: multiply
the wheel radius in the drivetrain's constants by it (or set the localizer's odometryScale to the scale).

Limits: the gyro's own scale error is in the result, and so is any error in the module locations, which a spin cannot tell from the wheel
radius.

  --fit-noise   Also fits the odometry noise formula (OdometryStepConfig's values). Each camera frame gives a fix: the robot's pose
                from that frame's corners alone. Pairs of fixes 0.5, 1 and 2 s apart show how far the odometry really drifted between
                them, which the formula should predict. The logs need driving with tags in view, at different speeds and with the
                slips, bumps and collisions the robot meets; calibrated cameras (--apply a cameras or robot result); and tags where
                the configs say they are: a field with its layout, or a learned map (--apply a tags or all result). At home, use
                robot --fit-noise instead, which uses the trusted tag and the tags the cameras' solve placed. Without spins in the
                logs, the scale stays as the configs (or the applied results) have it.
                The report gives each value with its standard deviation, which quality signals helped (by the likelihood each adds)
                and which to drop, the predicted against the actual error, and a check on each half of the logs by values fitted on
                the other. The result's odometryNoise has every value: the fitted ones, and the kept ones as they were.
)";

        const char *const SWERVE_HELP = R"(gtsamcalibrator swerve [options] <batch files...>

Calibrates each swerve module against the others: the factor its wheel radius is off by, relative to the modules' mean, and the error
of its steering offset. A rigid robot's modules move together, so over any stretch of driving each module's displacement must equal
the robot's translation plus its turn about the module's location; what is left over, the kinematic residual, is smallest with the
right values. No camera or tag is needed. The command is optional: nothing else needs its result, and the library applies none of it.

The logs: any driving with turning, such as a match or a minute of driving around while turning both ways; both are needed, and
turning both ways cancels a delay between the modules' readings and the gyro's. The batch files must carry the modules' locations
(the config's swerveModuleLocations) and the module readings of every odometry step (GTSAMOdometryStepBuilder records them); a file
without them is refused. Steps with a collision, a gyro jump or a steering angle set anew, and stretches standing still, are left out,
and a gap in time ends the stretch before it.

Confirmed: every value is certain enough (0.005 for a factor, 0.5 degrees for an offset; the standard deviation holds the value's
spread over the eighths of the logs), and the values of each of the logs' two parts (alternating eighths), solved alone, lower the
kinematic residual in more of the other part's windows than chance gives: half of them, and three standard deviations of a count of
coin flips more. The values of a drivetrain with nothing to correct are noise, which lowers it in about half; it is reported as "not
confirmed: the logs show no module error to correct".

Refused, with the reason: logs that do not determine the values (driving without turning leaves the steering offset all modules share
open, and turning in place the modules' differences), module locations that fit the driving only in another order or with y negated
(the order that fits is named), and values no working drivetrain has.

Result (swerve.json): per module, in the order of the module locations, the factor to multiply its wheel radius by and the change of
its steering offset, in degrees, radians and rotations, each with its standard deviation and the two parts' values; the kinematic
residual before and after. The values go into the drivetrain's own constants: the change is added to the steering angle the robot code
reads, so an offset that is added to the encoder's raw angle (a CANcoder's MagnetOffset) grows by it. --apply does not take the file.

Limits: the factors' mean is 1, since driving cannot tell the scale all wheels share; gtsamcalibrator odometry finds that one, and
applying both corrects nothing twice. The gyro's scale is not estimated and does not reach the result. The module locations are taken
as exact. A wheel that spins more than the others through the whole log reports more than it drove and reads as a smaller wheel; one
that drags reads as a larger one.

  --output <directory>   Where swerve.json and swerve-report.txt are written (default: gtsamcalibrator-output in the current directory).
)";

        const char *const CAMERAS_HELP = R"(gtsamcalibrator cameras [options] <batch files...>

Calibrates each camera's mount (its pose on the robot) and its time offset (how much later than its timestamps it really captures),
against one trusted tag whose height, roll and pitch are known precisely. Its x, y and yaw can be anything: they define where the
solve's field is. In stages: the mounts, then the time offsets with the mounts fixed, then a short joint solve of both. The lens
calibration stays as PhotonVision measured it, unless --refine-intrinsics. With --keep-time-offsets, the time offsets stay as the batch
files have them, and a camera whose frames look more than 5 ms late or early is still reported.

Other tags seen in the logs are estimated too, as free poses (their poses in any layout are not used): each is a square of known size,
so it adds information without biasing anything. --ignore-other-tags leaves them out.

The logs: each camera sees the trusted tag from several distances and viewing angles, and the robot also turns in place in view of it,
both ways, which pins down a mount's x and y (the report shows how far it turned each way while each camera saw the tag). A camera that
faces elsewhere needs its own pass. Drive slowly. A camera with too little data is reported as not calibrated, with the reason.

Result (cameras.json): per camera, its mount as a robot-to-camera transform (x, y, z in meters; roll, pitch, yaw in radians), its time
offset and its intrinsics, each with the start value, the estimate, its standard deviations and whether the data tightened it, the stages
and whether each was kept, and the coverage; and the other tags as the solve placed them.

  --tag <id>              The trusted tag (default: the config's reference tag).
  --tag-height <meters>   The height of the trusted tag's center above the floor (default: its height in the batch file's layout).
  --tag-roll <degrees>    The trusted tag's roll and pitch, as in a WPILib field layout (default: the layout's, 0 for an upright tag).
  --tag-pitch <degrees>
  --refine-intrinsics     Also estimates the lens calibration in the joint solve, around PhotonVision's values.
  --keep-time-offsets     Keeps the time offsets as the batch files have them (they are only checked).
  --ignore-other-tags     Uses the trusted tag only.
)";

        const char *const ROBOT_HELP = R"(gtsamcalibrator robot [options] <batch files...>

The usual calibration of a robot at home: odometry, then cameras with the odometry result applied, on the same batch files, in one run.
The logs need both: spins in place (the odometry part, which can be in view of the tag or not) and the trusted tag seen from many places
(the cameras part). See gtsamcalibrator odometry --help and gtsamcalibrator cameras --help for what each part needs.

Result (robot.json): both results, which --apply takes as one file.

  --tag, --tag-height, --tag-roll, --tag-pitch, --refine-intrinsics, --keep-time-offsets, --ignore-other-tags   As for cameras.
  --fit-noise   After the cameras, fits the odometry noise formula (see odometry --help) against the calibrated cameras, the trusted
                tag and the other tags as the cameras' solve placed them. Then calibrates the cameras again with the fitted noise; while
                that changes them meaningfully (by more than half a standard deviation), fits the noise again against the new cameras,
                up to three cameras passes in all. The report shows each pass's change.
)";

        const char *const TAGS_HELP = R"(gtsamcalibrator tags [options] <batch files...>

Learns the field's tag map, for a robot whose cameras are calibrated (apply the robot result with --apply). Every tag's full pose is
estimated, starting from the batch file's layout. Something must pin the whole map, which the data alone cannot:
  average     (the default) every tag is held loosely at its layout pose, so the map sits on the layout's average and one badly
              mounted tag barely moves it.
  reference   one tag, --tag, is held at its layout pose (with --hold planar, only its x, y and yaw; with --hold full, its whole pose).
              A small heading error in that tag turns the whole map, so it suits a tag whose pose was measured.

The logs: drive past every tag from several distances and angles, slowly. Tags seen only from far away or at one angle stay close to their
layout pose and are reported as not tightened. With several logs, each must cover the whole field: their results are combined one tag at a
time, so what a log measured between its tags is lost, and logs of two halves of the field do not line up with each other.

Result: tags.json (every tag's start pose, estimate and standard deviation, and its deviation from the layout, with large ones flagged)
and layout.json (the learned tags as a WPILib AprilTag field layout, which robot code and PhotonVision load).

  --gauge <average|reference>   How the map is pinned (default average).
  --tag <id>                    The reference tag (default: the config's).
  --hold <planar|full>          What the reference tag holds (default planar).
  --map                         Also writes map.txt, the library's own map: with how sure each tag is, for a localizer that goes on
                                learning from it on the robot. A localizer with fixed tags needs only layout.json.
)";

        const char *const ALL_HELP = R"(gtsamcalibrator all [options] <batch files...>

Calibrates everything from logs with a full field of tags and one tag whose height, roll and pitch are trusted, each stage starting
from the previous results: the odometry (when the logs turn in place), the cameras against the trusted tag, the tags with those
cameras, and then one joint solve of the cameras (with their time offsets, which many tags in view at once make well estimated) and the
tags together. The joint solve holds the trusted tag's whole pose, which keeps the vertical reference; with the average gauge, the map
is then moved in x, y and yaw to where that gauge pins it.

  --from-scratch   Frees everything at once instead, from the batch file's values, with wide priors. Quantities that trade off against
                   each other (camera pitch against tag height, for one) are reported as a warning; prefer the staged run.
  --tag, --tag-height, --tag-roll, --tag-pitch, --refine-intrinsics, --keep-time-offsets   As for cameras.
  --gauge, --hold, --map                                              As for tags.

Result (all.json, layout.json): everything, as the other commands write it.
)";

        const char *const BENCHMARK_HELP = R"(gtsamcalibrator benchmark [options] <batch files...>

Runs the batch files through the localizer at full speed, with the config they hold (changed by --apply and --lag when given), and
reports the time per cycle (mean, 99th percentile and maximum), the cycles over twice the median by what happened in them (a
reinitialization, a covariance, an estimation report, many frames), the slowest cycles, and the process's peak memory. Times are this
computer's; a robot's processor is slower. A localizer that faults is reported, and the command then exits with an error.

  --output <directory>   Also writes the report there.
  --priors <file>        A setting to compare: the batch files' config changed by the file, by the Java config's field names, which
                         here may also set smootherLagSeconds and the tag gauge. May be given more than once; each file is run, after
                         the batch files' own config, and the report ends with a table of them.
  --apply, --lag, --maximum-tag-distance   As for the calibration commands.
)";

        const char *const INSPECT_HELP = R"(gtsamcalibrator inspect [options] <batch files...>

Lists what each batch file holds: its localizers (a file has one per localizer the robot code created), their cameras and layout, the
estimation switches, the time span, the odometry rate, the frames per camera and the tags in them, the resets and pose candidates, the
turns in place, and whether the steps carry the quality signals. Use it to check that a log has what a calibration needs.

  --maximum-tag-distance <m>   Counts the tags as a calibration with this option would see them.
)";
    }

    std::optional<Options> parseCommandLine(const std::vector<std::string> &arguments, std::string &errorMessage) {
        Options options;
        if (arguments.empty() || arguments.front() == "--help" || arguments.front() == "-h" || arguments.front() == "help") {
            options.shouldShowHelp = true;
            if (arguments.size() > 1 && COMMAND_NAMES.count(arguments[1]) > 0)
                options.command = COMMAND_NAMES.at(arguments[1]);
            return options;
        }
        const auto command = COMMAND_NAMES.find(arguments.front());
        if (command == COMMAND_NAMES.end()) {
            errorMessage = "Unknown command " + arguments.front() + "; run gtsamcalibrator --help for the commands";
            return std::nullopt;
        }
        options.command = command->second;

        std::set<std::string> givenOptions;
        for (size_t i = 1; i < arguments.size(); i++) {
            const std::string &argument = arguments[i];
            if (argument == "--help" || argument == "-h") {
                options.shouldShowHelp = true;
                continue;
            }
            if (argument.rfind("--", 0) != 0) {
                const std::optional<std::vector<std::string>> files = expandBatchFile(argument, errorMessage);
                if (!files.has_value())
                    return std::nullopt;
                options.batchFiles.insert(options.batchFiles.end(), files->begin(), files->end());
                continue;
            }
            const size_t equalsPosition = argument.find('=');
            const std::string name = argument.substr(2, equalsPosition == std::string::npos ? std::string::npos : equalsPosition - 2);
            const auto specification = getOptionSpecifications().find(name);
            if (specification == getOptionSpecifications().end() ||
                std::find(specification->second.commands.begin(), specification->second.commands.end(), options.command.value()) ==
                specification->second.commands.end()) {
                errorMessage = getCommandName(options.command.value()) + " has no option --" + name + "; run gtsamcalibrator " +
                               getCommandName(options.command.value()) + " --help for its options";
                return std::nullopt;
            }
            if (!givenOptions.insert(name).second && !isOptionRepeatable(options.command.value(), name)) {
                errorMessage = "--" + name + " is given more than once";
                return std::nullopt;
            }
            std::string value;
            if (specification->second.hasValue) {
                if (equalsPosition != std::string::npos) {
                    value = argument.substr(equalsPosition + 1);
                } else if (i + 1 < arguments.size() && arguments[i + 1].rfind("--", 0) != 0) {
                    value = arguments[++i];
                } else {
                    errorMessage = "--" + name + " needs a value";
                    return std::nullopt;
                }
            } else if (equalsPosition != std::string::npos) {
                errorMessage = "--" + name + " takes no value";
                return std::nullopt;
            }
            const std::string valueError = specification->second.apply(value, options);
            if (!valueError.empty()) {
                errorMessage = "--" + name + " " + valueError + ", not " + value;
                return std::nullopt;
            }
        }

        if (options.shouldShowHelp)
            return options;
        if (options.batchFiles.empty()) {
            errorMessage = getCommandName(options.command.value()) + " needs at least one batch file";
            return std::nullopt;
        }
        if (options.referenceTagHold.has_value() && options.gauge != TagGauge::REFERENCE_TAG) {
            errorMessage = "--hold applies only with --gauge reference";
            return std::nullopt;
        }
        // The checks read each pose a while after it, once the smoother has corrected it, so the window must hold that while.
        if (options.lagSeconds.has_value() && options.command != Command::BENCHMARK && options.lagSeconds.value() < MINIMUM_CALIBRATION_LAG_SECONDS) {
            char text[200];
            std::snprintf(text, sizeof(text), "--lag must be at least %.0f s for a calibration: its checks read each pose %.0f s after it, once "
                                              "the smoother has corrected it", MINIMUM_CALIBRATION_LAG_SECONDS, EVALUATION_DELAY_SECONDS);
            errorMessage = text;
            return std::nullopt;
        }
        return options;
    }

    std::vector<std::string> getOptionNames(Command command) {
        std::vector<std::string> names;
        for (const auto &[name, specification] : getOptionSpecifications())
            if (std::find(specification.commands.begin(), specification.commands.end(), command) != specification.commands.end())
                names.push_back(name);
        return names;
    }

    bool doesOptionTakeValue(const std::string &name) {
        const auto specification = getOptionSpecifications().find(name);
        return specification != getOptionSpecifications().end() && specification->second.hasValue;
    }

    bool isOptionRepeatable(Command command, const std::string &name) {
        return name == "apply" || (name == "priors" && command == Command::BENCHMARK);
    }

    std::string getHelpText(std::optional<Command> command) {
        if (!command.has_value())
            return OVERVIEW_HELP;
        switch (command.value()) {
            case Command::ODOMETRY:
                return std::string(ODOMETRY_HELP) + SHARED_OPTIONS_HELP;
            case Command::SWERVE:
                return SWERVE_HELP;
            case Command::CAMERAS:
                return std::string(CAMERAS_HELP) + SHARED_OPTIONS_HELP;
            case Command::ROBOT:
                return std::string(ROBOT_HELP) + SHARED_OPTIONS_HELP;
            case Command::TAGS:
                return std::string(TAGS_HELP) + SHARED_OPTIONS_HELP;
            case Command::ALL:
                return std::string(ALL_HELP) + SHARED_OPTIONS_HELP;
            case Command::BENCHMARK:
                return BENCHMARK_HELP;
            case Command::INSPECT:
                return INSPECT_HELP;
        }
        return OVERVIEW_HELP;
    }

    std::string getCommandName(Command command) {
        for (const auto &[name, value] : COMMAND_NAMES)
            if (value == command)
                return name;
        return "";
    }

    std::vector<Command> getCommands() {
        std::vector<Command> commands;
        for (const auto &[name, command] : COMMAND_NAMES)
            commands.push_back(command);
        return commands;
    }
}
