package com.levyishai.frcgtsamlocalizer.wireformat;

/**
 * Bytes that are not a valid message of the binary format.
 */
public class WireFormatException extends RuntimeException {
    public WireFormatException(String message) {
        super(message);
    }
}
