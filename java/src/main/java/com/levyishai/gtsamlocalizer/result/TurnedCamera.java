package com.levyishai.gtsamlocalizer.result;

/**
 * A camera that is turned on its mount compared with how it was before, as after a hit. It is found from the camera's angle alone, against
 * the gyro and the flat floor, so a camera that moved without turning is not found. A robot that does not stand flat, on a bump or on a
 * game piece, can look like a turned camera while only one camera sees tags.
 *
 * @param cameraID    the camera's ID in the config
 * @param turnRadians by how much it is turned, about any axis
 */
public record TurnedCamera(int cameraID, double turnRadians) {
}
