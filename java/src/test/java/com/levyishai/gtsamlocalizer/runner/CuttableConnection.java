package com.levyishai.gtsamlocalizer.runner;

import java.io.Closeable;
import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.ArrayList;
import java.util.List;

/**
 * A port on this computer that passes every TCP connection on to a server's port, and can cut them, as a pulled network cable would, for
 * tests of what a program does when its connection to the robot is down for a while.
 */
final class CuttableConnection implements Closeable {
    private final ServerSocket listener = new ServerSocket(0, 0, InetAddress.getLoopbackAddress());
    private final int serverPort;
    private final List<Socket> sockets = new ArrayList<>();
    private boolean isCut = false;

    CuttableConnection(int serverPort) throws IOException {
        this.serverPort = serverPort;
        startThread(this::acceptConnections);
    }

    /**
     * @return the port to connect to instead of the server's
     */
    int getPort() {
        return listener.getLocalPort();
    }

    /**
     * Ends every connection, and each new one at once until {@link #restore}. Nothing passes anymore once this returns.
     */
    synchronized void cut() {
        isCut = true;
        sockets.forEach(CuttableConnection::closeQuietly);
        sockets.clear();
    }

    synchronized void restore() {
        isCut = false;
    }

    @Override
    public void close() throws IOException {
        listener.close();
        cut();
    }

    private void acceptConnections() {
        while (!listener.isClosed()) {
            try {
                passOn(listener.accept());
            } catch (IOException exception) {
                // The listener was closed, or the server is not there: the client then tries again.
            }
        }
    }

    private synchronized void passOn(Socket client) throws IOException {
        sockets.add(client);
        if (isCut) {
            cut();
            return;
        }
        final Socket server = new Socket(InetAddress.getLoopbackAddress(), serverPort);
        sockets.add(server);
        startThread(() -> copy(client, server));
        startThread(() -> copy(server, client));
    }

    private static void copy(Socket source, Socket destination) {
        try {
            source.getInputStream().transferTo(destination.getOutputStream());
        } catch (IOException exception) {
            // The connection was cut, or one side closed it.
        }
        closeQuietly(source);
        closeQuietly(destination);
    }

    private static void closeQuietly(Socket socket) {
        try {
            socket.close();
        } catch (IOException exception) {
            // It is not used anymore either way.
        }
    }

    private static void startThread(Runnable work) {
        final Thread thread = new Thread(work, "CuttableConnection");
        thread.setDaemon(true);
        thread.start();
    }
}
