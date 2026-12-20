package com.levyishai.frcgtsamlocalizer.result;

import java.util.List;

/**
 * What happened to one tag frame.
 */
public record FrameReport(int cameraID, double captureTimeSeconds, FrameDecision decision, double chiSquare, double chiSquareThreshold,
                          double rmsPixelError, List<Integer> tagIDs) {
}
