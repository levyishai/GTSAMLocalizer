package com.levyishai.frcgtsamlocalizer.runner;

import com.levyishai.frcgtsamlocalizer.CycleBatch;
import com.levyishai.frcgtsamlocalizer.config.LocalizerConfig;
import com.levyishai.frcgtsamlocalizer.result.EstimationReport;
import com.levyishai.frcgtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentLinkedDeque;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

/**
 * Runs the localizer on a solver thread of its own, so the robot's loop never waits for a solve. One thread makes every native call,
 * exports included, in the order they were asked for, and batches are solved strictly in order. The newest finished result is handed to the
 * loop with its cycle ID.
 * <p>
 * When the solver falls behind (the backlog limit), submit drops the new batch's tag frames and pose candidates, but never its odometry,
 * resets or commands, and reports it, so robot code can log it. When the queue is full, whole batches are dropped and the runner reports
 * itself overloaded. Batches waiting longer than the stall limit make it report a stall.
 */
public class AsyncRunner implements LocalizerRunner {
    public static final double DEFAULT_STALL_LIMIT_SECONDS = 0.2;
    /** 100 ms of a 50 Hz loop. */
    public static final int DEFAULT_BACKLOG_LIMIT = 5;
    /** 1 second of a 50 Hz loop. */
    public static final int DEFAULT_QUEUE_CAPACITY = 50;
    private static final long CLOSE_TIMEOUT_MILLISECONDS = 1000;

    private final LocalizerWorker worker = new LocalizerWorker();
    private final LinkedBlockingQueue<Runnable> jobs = new LinkedBlockingQueue<>();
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
    private boolean isOverloaded = false;

    /**
     * @param stallLimitSeconds how long batches may wait before the runner reports a stall. Live learning's solves take longer, so a robot
     *                          that learns live may need a longer limit
     * @param backlogLimit      from this many waiting batches on, new batches' tag frames are dropped
     * @param queueCapacity     from this many waiting batches on, new batches are dropped whole
     * @param nanosecondClock   the clock for the stall limit, which tests replace
     */
    public AsyncRunner(double stallLimitSeconds, int backlogLimit, int queueCapacity, LongSupplier nanosecondClock) {
        this.stallLimitNanos = (long) (stallLimitSeconds * 1e9);
        this.backlogLimit = backlogLimit;
        this.queueCapacity = queueCapacity;
        this.nanosecondClock = nanosecondClock;
        solverThread = new Thread(this::runJobs, "FRCGtsamLocalizer solver");
        solverThread.setDaemon(true);
        solverThread.start();
    }

    public AsyncRunner() {
        this(DEFAULT_STALL_LIMIT_SECONDS, DEFAULT_BACKLOG_LIMIT, DEFAULT_QUEUE_CAPACITY, System::nanoTime);
    }

    @Override
    public void start(LocalizerConfig config, String mapText) {
        final byte[] configMessage = WireFormat.encodeConfig(config), mapMessage = WireFormat.encodeMap(mapText);
        addJob(() -> worker.start(configMessage, mapMessage));
    }

    @Override
    public synchronized SubmitReport submit(CycleBatch batch) {
        final int waitingCount = waitingBatchCount.get();
        if (waitingCount < backlogLimit)
            isOverloaded = false;
        if (waitingCount >= queueCapacity) {
            isOverloaded = true;
            droppedBatchCount.incrementAndGet();
            return new SubmitReport(false, true);
        }

        final boolean shouldDropVision = waitingCount >= backlogLimit;
        if (shouldDropVision)
            droppedVisionCycleCount.incrementAndGet();
        final byte[] batchMessage = WireFormat.encodeBatch(shouldDropVision ? batch.createWithoutVision() : batch);
        waitingBatchCount.incrementAndGet();
        waitingBatchSubmitNanos.addLast(nanosecondClock.getAsLong());
        addJob(() -> {
            try {
                worker.process(batchMessage);
            } finally {
                waitingBatchSubmitNanos.pollFirst();
                waitingBatchCount.decrementAndGet();
            }
        });
        return new SubmitReport(shouldDropVision, false);
    }

    @Override
    public synchronized RunnerStatus getStatus() {
        final LocalizerWorker.Snapshot snapshot = latestSnapshot.get();
        final Long oldestSubmitNanos = waitingBatchSubmitNanos.peekFirst();
        final boolean isStalled = oldestSubmitNanos != null && nanosecondClock.getAsLong() - oldestSubmitNanos > stallLimitNanos;
        return new RunnerStatus(snapshot.latestResult(), snapshot.latestResultMessage(), isStalled, isOverloaded, waitingBatchCount.get(),
                snapshot.meanSolveTimeSeconds(), snapshot.p99SolveTimeSeconds(), snapshot.maximumSolveTimeSeconds(), droppedVisionCycleCount.get(),
                droppedBatchCount.get(), snapshot.faultCode(), snapshot.faultMessage(), snapshot.batchFileError());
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
    public void startWritingBatches(Path path) {
        addJob(() -> worker.startWritingBatches(path));
    }

    @Override
    public void injectNativeFault() {
        addJob(worker::injectNativeFault);
    }

    /**
     * For tests: delays the solver thread's next job, as a slow solve would.
     */
    public void injectSolverDelay(double seconds) {
        nextJobDelayNanos.set((long) (seconds * 1e9));
    }

    /**
     * Stops the solver thread after the jobs already asked for, and frees the localizer. If the thread does not stop in time, for example
     * inside a very long solve, it is left to end with the program, and the localizer is not freed.
     */
    @Override
    public void close() {
        if (!isRunning)
            return;
        addJob(() -> {
            isRunning = false;
            worker.close();
        });
        try {
            solverThread.join(CLOSE_TIMEOUT_MILLISECONDS);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
        }
    }

    private <T> CompletableFuture<T> callOnSolverThread(Supplier<T> call) {
        final CompletableFuture<T> future = new CompletableFuture<>();
        addJob(() -> future.complete(call.get()));
        return future;
    }

    private void addJob(Runnable job) {
        jobs.add(job);
    }

    private void runJobs() {
        while (isRunning) {
            try {
                final Runnable job = jobs.take();
                delayIfInjected();
                job.run();
            } catch (InterruptedException exception) {
                return;
            } catch (RuntimeException | LinkageError exception) {
                worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, exception.toString());
            }
            latestSnapshot.set(worker.createSnapshot());
        }
    }

    private void delayIfInjected() throws InterruptedException {
        final long delayNanos = nextJobDelayNanos.getAndSet(0);
        if (delayNanos > 0)
            Thread.sleep(delayNanos / 1_000_000, (int) (delayNanos % 1_000_000));
    }
}
