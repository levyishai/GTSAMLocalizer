package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerException;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentLinkedDeque;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

/**
 * Runs the localizer on a solver thread of its own, so the robot's loop never waits for a solve. That thread makes every native call,
 * exports included, in the order they were asked for, and solves batches strictly in order. The status holds the newest finished result,
 * usually a cycle or two old; {@link com.levyishai.gtsamlocalizer.GTSAMSmartPoseProvider} moves its pose to the present with odometry.
 * <p>
 * When the solver falls behind, so that the backlog limit's number of batches are waiting, submit drops the new batch's tag frames and pose
 * candidates but keeps its odometry, resets and commands, and says so in its report. When the queue capacity's number of batches are
 * waiting, whole batches are dropped and the status reports an overload. A batch waiting longer than the stall limit makes the status
 * report a stall. Nothing throws: a config or batch that cannot be encoded shows as a fault in the status. After {@link #close()}, batches
 * are dropped and exports fail.
 */
public class GTSAMAsyncRunner implements GTSAMLocalizerRunner {
    /** The default stall limit, in seconds. */
    public static final double DEFAULT_STALL_LIMIT_SECONDS = 0.2;
    /** The default backlog limit: 100 ms of a 50 Hz loop. */
    public static final int DEFAULT_BACKLOG_LIMIT = 5;
    /** The default queue capacity: one second of a 50 Hz loop. */
    public static final int DEFAULT_QUEUE_CAPACITY = 50;
    private static final long CLOSE_TIMEOUT_MILLISECONDS = 1000;

    private final LocalizerWorker worker = new LocalizerWorker();
    private final LinkedBlockingQueue<Job> jobs = new LinkedBlockingQueue<>();
    /** When each waiting batch was submitted, oldest first. */
    private final ConcurrentLinkedDeque<Long> waitingBatchSubmitNanos = new ConcurrentLinkedDeque<>();
    private final AtomicInteger waitingBatchCount = new AtomicInteger();
    private final AtomicReference<LocalizerWorker.Snapshot> latestSnapshot = new AtomicReference<>(worker.createSnapshot());
    private final AtomicLong droppedVisionCycleCount = new AtomicLong(), droppedBatchCount = new AtomicLong();
    private final AtomicLong nextJobDelayNanos = new AtomicLong();
    private final Thread solverThread;
    private final LongSupplier nanosecondClock;
    private final long stallLimitNanos;
    private final int backlogLimit, queueCapacity;
    private volatile boolean isRunning = true;
    /** Why the last config or batch could not be encoded on the caller's thread, or an empty text. A good start clears it. */
    private volatile String encodingFaultMessage = "";
    private boolean isClosed = false;
    private boolean isOverloaded = false;

    private record Job(Runnable action, boolean isBatch, Runnable onCancel) {
        void cancel() {
            if (onCancel != null)
                onCancel.run();
        }
    }

    /**
     * Creates the runner and starts its solver thread, a daemon thread named "GTSAMLocalizer solver". No localizer runs until
     * {@link #start}.
     *
     * @param stallLimitSeconds how long, in seconds, the oldest waiting batch may wait before the status reports a stall. Solves take
     *                          longer while quantities are estimated live, so a robot that learns live may need a longer limit
     * @param backlogLimit      from this many waiting batches on, submitted batches lose their tag frames and pose candidates
     * @param queueCapacity     from this many waiting batches on, submitted batches are dropped whole
     * @param nanosecondClock   the clock that times the stall limit, in nanoseconds, such as {@code System::nanoTime}
     */
    public GTSAMAsyncRunner(double stallLimitSeconds, int backlogLimit, int queueCapacity, LongSupplier nanosecondClock) {
        this.stallLimitNanos = (long) (stallLimitSeconds * 1e9);
        this.backlogLimit = backlogLimit;
        this.queueCapacity = queueCapacity;
        this.nanosecondClock = nanosecondClock;
        solverThread = new Thread(this::runJobs, "GTSAMLocalizer solver");
        solverThread.setDaemon(true);
        solverThread.start();
    }

    /**
     * Creates the runner with the default limits, timed by {@code System.nanoTime()}.
     */
    public GTSAMAsyncRunner() {
        this(DEFAULT_STALL_LIMIT_SECONDS, DEFAULT_BACKLOG_LIMIT, DEFAULT_QUEUE_CAPACITY, System::nanoTime);
    }

    @Override
    public synchronized void start(GTSAMLocalizerConfig config, String mapText) {
        if (isClosed)
            return;
        final byte[] configMessage, mapMessage;
        try {
            configMessage = WireFormat.encodeConfig(config);
            mapMessage = WireFormat.encodeMap(mapText);
        } catch (Throwable throwable) {
            encodingFaultMessage = "The config could not be encoded: " + throwable;
            return;
        }
        // The batches still queued would only be solved by the localizer this start replaces, so they are dropped.
        dropQueuedBatches();
        if (addJob(new Job(() -> worker.start(configMessage, mapMessage), false, null)))
            encodingFaultMessage = "";
    }

    @Override
    public synchronized SubmitReport submit(GTSAMCycleBatch batch) {
        final int waitingCount = waitingBatchCount.get();
        if (waitingCount < backlogLimit)
            isOverloaded = false;
        if (isClosed || waitingCount >= queueCapacity) {
            isOverloaded = !isClosed;
            droppedBatchCount.incrementAndGet();
            return new SubmitReport(false, true);
        }

        final boolean shouldDropVision = waitingCount >= backlogLimit;
        final byte[] batchMessage;
        try {
            batchMessage = WireFormat.encodeBatch(shouldDropVision ? batch.createWithoutVision() : batch);
        } catch (Throwable throwable) {
            final String message = "A batch could not be encoded: " + throwable;
            encodingFaultMessage = message;
            addJob(new Job(() -> worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, message), false, null));
            droppedBatchCount.incrementAndGet();
            return new SubmitReport(false, true);
        }
        if (shouldDropVision)
            droppedVisionCycleCount.incrementAndGet();
        waitingBatchCount.incrementAndGet();
        waitingBatchSubmitNanos.addLast(nanosecondClock.getAsLong());
        addJob(new Job(() -> {
            try {
                worker.process(batchMessage);
            } finally {
                waitingBatchSubmitNanos.pollFirst();
                waitingBatchCount.decrementAndGet();
            }
        }, true, () -> {
            waitingBatchSubmitNanos.pollFirst();
            waitingBatchCount.decrementAndGet();
        }));
        return new SubmitReport(shouldDropVision, false);
    }

    @Override
    public synchronized RunnerStatus getStatus() {
        final LocalizerWorker.Snapshot snapshot = latestSnapshot.get();
        final int waitingCount = waitingBatchCount.get();
        if (waitingCount < backlogLimit)
            isOverloaded = false;
        final Long oldestSubmitNanos = waitingBatchSubmitNanos.peekFirst();
        final boolean isStalled = oldestSubmitNanos != null && nanosecondClock.getAsLong() - oldestSubmitNanos > stallLimitNanos;
        final String encodingFault = encodingFaultMessage;
        final boolean hasEncodingFault = snapshot.faultCode() == FaultCode.NONE && !encodingFault.isEmpty();
        return new RunnerStatus(snapshot.latestResult(), snapshot.latestResultMessage(), isStalled, isOverloaded, waitingCount,
                snapshot.meanSolveTimeSeconds(), snapshot.p99SolveTimeSeconds(), snapshot.maximumSolveTimeSeconds(), droppedVisionCycleCount.get(),
                droppedBatchCount.get(), hasEncodingFault ? FaultCode.UNEXPECTED_EXCEPTION : snapshot.faultCode(),
                hasEncodingFault ? encodingFault : snapshot.faultMessage(), snapshot.batchFileError());
    }

    @Override
    public CompletableFuture<String> exportMap() {
        return callOnSolverThread(worker::exportMap);
    }

    @Override
    public CompletableFuture<String> exportLayoutJson() {
        return callOnSolverThread(worker::exportLayoutJson);
    }

    @Override
    public CompletableFuture<String> exportCalibrationJson() {
        return callOnSolverThread(worker::exportCalibrationJson);
    }

    @Override
    public CompletableFuture<EstimationReport> createEstimationReport() {
        return this.<EstimationReport>callOnSolverThread(worker::createEstimationReport);
    }

    @Override
    public CompletableFuture<List<String>> getWarnings() {
        return callOnSolverThread(worker::getWarnings);
    }

    @Override
    public void startWritingBatches(Path path) {
        addJob(new Job(() -> worker.startWritingBatches(path), false, null));
    }

    @Override
    public void injectNativeFault() {
        addJob(new Job(worker::injectNativeFault, false, null));
    }

    /**
     * For tests: delays the solver thread's next job, as a slow solve would.
     *
     * @param seconds how long to delay it
     */
    public void injectSolverDelay(double seconds) {
        nextJobDelayNanos.set((long) (seconds * 1e9));
    }

    /**
     * Stops the solver thread once the jobs already asked for are done, and frees the localizer and the batch file, waiting up to one
     * second. Later batches are dropped, and later exports return failed futures. If the thread does not stop in time, for example during a
     * very long solve, it is left to end with the program, and the localizer is not freed.
     */
    @Override
    public void close() {
        synchronized (this) {
            if (isClosed)
                return;
            jobs.add(new Job(() -> {
                isRunning = false;
                worker.close();
            }, false, null));
            isClosed = true;
        }
        try {
            solverThread.join(CLOSE_TIMEOUT_MILLISECONDS);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
        }
    }

    /**
     * @return the call's value, from the solver thread, or a failed future if the runner is closed or the call threw
     */
    private <T> CompletableFuture<T> callOnSolverThread(Supplier<T> call) {
        final CompletableFuture<T> future = new CompletableFuture<>();
        final boolean wasAdded = addJob(new Job(() -> {
            try {
                future.complete(call.get());
            } catch (Throwable throwable) {
                future.completeExceptionally(throwable);
            }
        }, false, () -> future.completeExceptionally(new GTSAMLocalizerException("The runner is closed"))));
        if (!wasAdded)
            future.completeExceptionally(new GTSAMLocalizerException("The runner is closed"));
        return future;
    }

    /**
     * @return whether the job was added: after close, no job is
     */
    private synchronized boolean addJob(Job job) {
        if (isClosed)
            return false;
        jobs.add(job);
        return true;
    }

    private void dropQueuedBatches() {
        jobs.removeIf(job -> {
            if (!job.isBatch())
                return false;
            job.cancel();
            return true;
        });
    }

    private void runJobs() {
        try {
            while (isRunning) {
                try {
                    final Job job = jobs.take();
                    delayIfInjected();
                    job.action().run();
                } catch (InterruptedException exception) {
                    Thread.currentThread().interrupt();
                    break;
                } catch (Throwable throwable) {
                    worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
                }
                try {
                    latestSnapshot.set(worker.createSnapshot());
                } catch (Throwable throwable) {
                    worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
                }
            }
        } finally {
            isRunning = false;
            synchronized (this) {
                isClosed = true;
            }
            worker.close();
            Job remaining;
            while ((remaining = jobs.poll()) != null)
                remaining.cancel();
        }
    }

    private void delayIfInjected() throws InterruptedException {
        final long delayNanos = nextJobDelayNanos.getAndSet(0);
        if (delayNanos > 0)
            Thread.sleep(delayNanos / 1_000_000, (int) (delayNanos % 1_000_000));
    }
}
