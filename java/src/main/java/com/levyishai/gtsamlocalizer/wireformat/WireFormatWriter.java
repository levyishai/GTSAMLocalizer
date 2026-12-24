package com.levyishai.gtsamlocalizer.wireformat;

import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;

import java.nio.charset.StandardCharsets;
import java.util.Arrays;

/**
 * Writes one message of the binary format: its type, the format version and one record. Little-endian, as the native side reads it.
 */
class WireFormatWriter {
    private static final int RECORD_LENGTH_SIZE = 4;

    private byte[] bytes = new byte[256];
    private int size = 0;

    WireFormatWriter(int messageType) {
        writeUint8(messageType);
        writeLittleEndian(WireFormat.FORMAT_VERSION, 2);
    }

    void writeUint8(int value) {
        ensureCapacity(1);
        bytes[size++] = (byte) value;
    }

    void writeInt32(int value) {
        writeLittleEndian(value, 4);
    }

    void writeInt64(long value) {
        writeLittleEndian(value, 8);
    }

    /**
     * Writes a double's IEEE-754 bits as they are, so NaN passes through.
     */
    void writeDouble(double value) {
        writeLittleEndian(Double.doubleToRawLongBits(value), 8);
    }

    void writeBool(boolean value) {
        writeUint8(value ? 1 : 0);
    }

    void writeCount(int count) {
        if (count < 0)
            throw new IllegalArgumentException("Count cannot be negative: " + count);
        writeLittleEndian(count, 4);
    }

    void writeString(String value) {
        final byte[] utf8 = value.getBytes(StandardCharsets.UTF_8);
        writeCount(utf8.length);
        ensureCapacity(utf8.length);
        System.arraycopy(utf8, 0, bytes, size, utf8.length);
        size += utf8.length;
    }

    void writeDoubles(double[] values) {
        for (double value : values)
            writeDouble(value);
    }

    /**
     * Writes a pose as its translation and its quaternion {w, x, y, z}, with w made non-negative.
     */
    void writePose(Translation3d translation, Rotation3d rotation) {
        writeDouble(translation.getX());
        writeDouble(translation.getY());
        writeDouble(translation.getZ());
        final Quaternion quaternion = rotation.getQuaternion();
        final double sign = quaternion.getW() < 0 ? -1 : 1;
        writeDouble(sign * quaternion.getW());
        writeDouble(sign * quaternion.getX());
        writeDouble(sign * quaternion.getY());
        writeDouble(sign * quaternion.getZ());
    }

    /**
     * Writes a record: its length, then the fields the given code writes.
     */
    void writeRecord(Runnable writeFields) {
        final int lengthPosition = size;
        writeCount(0);
        writeFields.run();
        final int length = size - lengthPosition - RECORD_LENGTH_SIZE;
        for (int i = 0; i < RECORD_LENGTH_SIZE; i++)
            bytes[lengthPosition + i] = (byte) (length >>> (8 * i));
    }

    byte[] toByteArray() {
        return Arrays.copyOf(bytes, size);
    }

    private void writeLittleEndian(long value, int byteCount) {
        ensureCapacity(byteCount);
        for (int i = 0; i < byteCount; i++)
            bytes[size++] = (byte) (value >>> (8 * i));
    }

    private void ensureCapacity(int extraBytes) {
        if (extraBytes < 0 || size > Integer.MAX_VALUE - extraBytes)
            throw new IllegalArgumentException("WireFormat message exceeds maximum byte array size");
        final int required = size + extraBytes;
        if (required > bytes.length) {
            final int doubled = bytes.length > Integer.MAX_VALUE / 2 ? Integer.MAX_VALUE : bytes.length * 2;
            bytes = Arrays.copyOf(bytes, Math.max(doubled, required));
        }
    }
}
