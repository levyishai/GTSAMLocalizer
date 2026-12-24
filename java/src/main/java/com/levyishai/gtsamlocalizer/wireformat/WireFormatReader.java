package com.levyishai.gtsamlocalizer.wireformat;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;

import java.nio.ByteBuffer;
import java.nio.charset.CharacterCodingException;
import java.nio.charset.CodingErrorAction;
import java.nio.charset.StandardCharsets;

/**
 * Reads one record's fields, like the native reader: a field missing at the record's end, from an older writer, reads as the given default;
 * a field cut off in the middle, a record longer than the bytes left, or a count larger than the bytes left can hold throws.
 */
class WireFormatReader {
    private static final int RECORD_LENGTH_SIZE = 4;
    private static final int POSE_SIZE = 7 * 8;

    private final byte[] bytes;
    private final int end;
    private int position;

    WireFormatReader(byte[] bytes, int position, int end) {
        this.bytes = bytes;
        this.position = position;
        this.end = end;
    }

    int getRemainingSize() {
        return end - position;
    }

    int readUint8(int defaultValue) {
        return (int) readLittleEndian(1, defaultValue);
    }

    int readInt32(int defaultValue) {
        return (int) readLittleEndian(4, defaultValue & 0xFFFFFFFFL);
    }

    long readInt64(long defaultValue) {
        return readLittleEndian(8, defaultValue);
    }

    double readDouble(double defaultValue) {
        return Double.longBitsToDouble(readLittleEndian(8, Double.doubleToRawLongBits(defaultValue)));
    }

    boolean readBool(boolean defaultValue) {
        final int value = readUint8(defaultValue ? 1 : 0);
        if (value > 1)
            throw new WireFormatException("A boolean is neither 0 nor 1");
        return value == 1;
    }

    /**
     * @return the count, after checking that the bytes left can hold that many elements of the given minimum size
     */
    int readCount(int minimumElementSize) {
        final long count = readLittleEndian(4, 0);
        if (count * minimumElementSize > getRemainingSize())
            throw new WireFormatException("A count is larger than the bytes left can hold");
        return (int) count;
    }

    String readString(String defaultValue) {
        if (getRemainingSize() == 0)
            return defaultValue;
        final int size = readCount(1);
        final String value;
        try {
            value = StandardCharsets.UTF_8.newDecoder()
                    .onMalformedInput(CodingErrorAction.REPORT)
                    .onUnmappableCharacter(CodingErrorAction.REPORT)
                    .decode(ByteBuffer.wrap(bytes, position, size))
                    .toString();
        } catch (CharacterCodingException exception) {
            throw new WireFormatException("A string is not valid UTF-8", exception);
        }
        position += size;
        return value;
    }

    Pose3d readPose() {
        return readPose(false);
    }

    Pose3d readPose(boolean isRequired) {
        if (getRemainingSize() == 0) {
            if (isRequired)
                throw new WireFormatException("A pose is missing");
            return new Pose3d();
        }
        if (getRemainingSize() < POSE_SIZE)
            throw new WireFormatException("A pose is cut off");
        final double x = readDouble(0), y = readDouble(0), z = readDouble(0);
        final double w = readDouble(1), quaternionX = readDouble(0), quaternionY = readDouble(0), quaternionZ = readDouble(0);
        return new Pose3d(new Translation3d(x, y, z), new Rotation3d(new Quaternion(w, quaternionX, quaternionY, quaternionZ)));
    }

    /**
     * @param isRequired whether the record must be there, as an element of a list or a value whose presence was written, rather than a
     *                   field an older writer may not have written
     * @return a reader of the next record, which this reader moves past
     */
    WireFormatReader readRecord(boolean isRequired) {
        if (getRemainingSize() == 0 && !isRequired)
            return new WireFormatReader(bytes, position, position);
        if (getRemainingSize() < RECORD_LENGTH_SIZE)
            throw new WireFormatException("A record is cut off");
        final long length = readLittleEndian(4, 0);
        if (isRequired && length == 0)
            throw new WireFormatException("A required record is empty");
        if (length > getRemainingSize())
            throw new WireFormatException("A record is longer than the bytes left");
        final WireFormatReader record = new WireFormatReader(bytes, position, position + (int) length);
        position += (int) length;
        return record;
    }

    private long readLittleEndian(int byteCount, long defaultValue) {
        if (getRemainingSize() == 0)
            return defaultValue;
        if (getRemainingSize() < byteCount)
            throw new WireFormatException("A field is cut off");
        long value = 0;
        for (int i = 0; i < byteCount; i++)
            value |= (bytes[position + i] & 0xFFL) << (8 * i);
        position += byteCount;
        return value;
    }
}
