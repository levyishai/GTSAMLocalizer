#include "frcgtsamlocalizer/simulator/FieldLayout.h"

#include "Csv.h"

#include <fstream>
#include <stdexcept>
#include <vector>

namespace frcgtsamlocalizer::simulator {
    namespace {
        const std::string FIELD_SIZE_COMMENT = "# field length and width (meters):";
    }

    FieldLayout FieldLayout::load(const std::string &csvPath) {
        std::ifstream file(csvPath);
        if (!file)
            throw std::runtime_error("Cannot open the field layout " + csvPath);

        FieldLayout layout;
        std::string line;
        while (std::getline(file, line)) {
            if (line.rfind(FIELD_SIZE_COMMENT, 0) == 0) {
                const std::vector<double> size = parseNumbers(line.substr(FIELD_SIZE_COMMENT.size()), ' ');
                layout.lengthMeters = size.at(0);
                layout.widthMeters = size.at(1);
                continue;
            }
            if (line.empty() || line[0] == '#')
                continue;

            const std::vector<double> values = parseNumbers(line, ',');
            if (values.size() != 8)
                throw std::runtime_error("Bad field layout line: " + line);
            TagConfig tag;
            tag.fieldToTag = gtsam::Pose3(gtsam::Rot3::Quaternion(values[4], values[5], values[6], values[7]),
                                          gtsam::Point3(values[1], values[2], values[3]));
            layout.tags[static_cast<int>(values[0])] = tag;
        }

        return layout;
    }
}
