package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerException;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.ArrayList;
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
 * waiting, whole batches are dropped and the status reports an overload. A dropped batch's odometry and tag frames are lost, but not what
 * robot code gives only once: its reset, a reinitialization request and a map freeze go into the next batch the runner takes, the reset
 * unchanged, with its own time, so robot code never has to give them again. The reset that reaches the localizer is the one that would
 * stand had no batch been dropped: a reset given later replaces it, in a later dropped batch or in the batch that is taken. A batch
 * waiting longer than the stall limit makes the status report a stall. Nothing throws: a config or batch that cannot be encoded shows as a
 * fault in the status. After {@link #close()}, batches are dropped and exports fail.
 */
public class GTSAMAsyncRunner implements GTSAMLocalizerRunner {
    /** The default stall limit, in seconds. */
    public static final double DEFAULT_STALL_LIMIT_SECONDS = 0.2;
    /** The default backlog limit: 100 ms of a 50 Hz loop. */
    public static final int DEFAULT_BACKLOG_LIMIT = 5;
    /** The default queue capacity: one second of a 50 Hz loop. */
    public static final int DEFAULT_QUEUE_CAPACITY = 50;
    private static final long CLOSE_TIMEOUT_MILLISECONDS = 1000;
    /**
     * The solver thread's stack. While learning, the native solver needs about 240 KB, close to a small JVM's default for a thread, and a
     * stack that overflows in native code ends the robot program. Only what is used takes memory. The library's StackTest solves in half of it.
     */
    private static final long SOLVER_STACK_BYTES = 2 * 1024 * 1024;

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
    /** Why the last config could not be encoded on the caller's thread, so no localizer was started; empty after a good start. */
    private volatile String encodingFaultMessage = "";
    private boolean isClosed = false;
    private boolean isOverloaded = false;
    private SubmitReport latestSubmitReport = SubmitReport.TAKEN;
    private final DroppedBatchCarry droppedBatchCarry = new DroppedBatchCarry();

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
        solverThread = new Thread(null, this::runJobs, "GTSAMLocalizer solver", SOLVER_STACK_BYTES);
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
        // The batches still queued would only be solved by the localizer this start replaces, so they are dropped, with what was kept of
        // the batches dropped before.
        dropQueuedBatches();
        droppedBatchCarry.clear();
        latestSubmitReport = SubmitReport.TAKEN;
        if (addJob(Job.of(() -> worker.start(configMessage, mapMessage))))
            encodingFaultMessage = "";
    }

    @Override
    public synchronized SubmitReport submit(GTSAMCycleBatch batch) {
        latestSubmitReport = addBatch(batch);
        return latestSubmitReport;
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
        return new RunnerStatus(snapshot.latestResult(), isStalled, isOverloaded, waitingCount, snapshot.meanSolveTimeSeconds(),
                snapshot.p99SolveTimeSeconds(), snapshot.maximumSolveTimeSeconds(), droppedVisionCycleCount.get(), droppedBatchCount.get(),
                hasEncodingFault ? FaultCode.UNEXPECTED_EXCEPTION : snapshot.faultCode(), hasEncodingFault ? encodingFault : snapshot.faultMessage(),
                snapshot.batchFileError(), latestSubmitReport.wasBatchDropped(), latestSubmitReport.wasVisionDropped());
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
        addJob(Job.of(() -> worker.startWritingBatches(path)));
    }

    @Override
    public void injectNativeFault() {
        addJob(Job.of(worker::injectNativeFault));
    }

    /**
     * For tests: delays the solver thread's next job, as a slow solve would.
     *
     * @param seconds how long to delay it
     */
    void injectSolverDelay(double seconds) {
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
            jobs.add(Job.of(() -> {
                isRunning = false;
                worker.close();
            }));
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
        final Runnable failAsClosed = () -> future.completeExceptionally(new GTSAMLocalizerException("The runner is closed"));
        final boolean wasAdded = addJob(Job.of(() -> {
            try {
                future.complete(call.get());
            } catch (Throwable throwable) {
                future.completeExceptionally(throwable);
            }
        }, failAsClosed));
        if (!wasAdded)
            failAsClosed.run();
        return future;
    }

    /**
     * Queues a batch for the solver thread, without its tag frames and pose candidates when the solver has fallen behind, unless the queue
     * is full. A batch dropped for a full queue leaves its reset and its commands for the next batch that is queued.
     */
    private SubmitReport addBatch(GTSAMCycleBatch batch) {
        final int waitingCount = waitingBatchCount.get();
        if (waitingCount < backlogLimit)
            isOverloaded = false;
        if (isClosed || waitingCount >= queueCapacity) {
            isOverloaded = !isClosed;
            droppedBatchCount.incrementAndGet();
            if (!isClosed)
                droppedBatchCarry.keep(batch);
            return SubmitReport.BATCH_DROPPED;
        }

        final boolean shouldDropVision = waitingCount >= backlogLimit;
        final byte[] batchMessage;
        try {
            // What was kept is handed over once, also if this batch then cannot be encoded: a kept reset that cannot be encoded would
            // otherwise fail every batch after it.
            final GTSAMCycleBatch batchWithCarry = droppedBatchCarry.addTo(batch);
            batchMessage = WireFormat.encodeBatch(shouldDropVision ? batchWithCarry.createWithoutVision() : batchWithCarry);
        } catch (Throwable throwable) {
            final String message = "A batch could not be encoded: " + throwable;
            addJob(Job.of(() -> worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, message)));
            droppedBatchCount.incrementAndGet();
            return SubmitReport.BATCH_DROPPED;
        }
        if (shouldDropVision)
            droppedVisionCycleCount.incrementAndGet();
        final Long submitNanos = nanosecondClock.getAsLong();
        waitingBatchCount.incrementAndGet();
        waitingBatchSubmitNanos.addLast(submitNanos);
        final Runnable releaseWaitingBatch = () -> releaseWaitingBatch(submitNanos);
        addJob(Job.ofBatch(() -> {
            try {
                worker.process(batchMessage);
            } finally {
                releaseWaitingBatch.run();
            }
        }, releaseWaitingBatch));
        return new SubmitReport(shouldDropVision, false);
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

    /**
     * Forgets a waiting batch that was solved or dropped. It removes the batch's own submit time: a dropped batch is not the oldest one
     * waiting when another is being solved, and removing the oldest time instead would hide that solve's stall.
     */
    private void releaseWaitingBatch(Long submitNanos) {
        waitingBatchSubmitNanos.remove(submitNanos);
        waitingBatchCount.decrementAndGet();
    }

    /**
     * Takes every waiting job out of the queue first: a job is then either here or with the solver thread, never with both, so no batch is
     * released twice. The jobs that are not batches go back in their order; nothing else is added meanwhile, since adding needs this lock.
     */
    private synchronized void dropQueuedBatches() {
        final List<Job> waitingJobs = new ArrayList<>();
        jobs.drainTo(waitingJobs);
        for (Job job : waitingJobs) {
            if (job.isBatch())
                job.cancel();
            else
                jobs.add(job);
        }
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
                publishSnapshot();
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

    /**
     * Publishes the worker's state. If the state cannot be read, the last published one is published again as faulted, so the status
     * still shows the failure.
     */
    private void publishSnapshot() {
        try {
            latestSnapshot.set(worker.createSnapshot());
        } catch (Throwable throwable) {
            worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
            final LocalizerWorker.Snapshot previous = latestSnapshot.get();
            latestSnapshot.set(new LocalizerWorker.Snapshot(previous.latestResult(), previous.meanSolveTimeSeconds(),
                    previous.p99SolveTimeSeconds(), previous.maximumSolveTimeSeconds(), FaultCode.UNEXPECTED_EXCEPTION, throwable.toString(),
                    previous.batchFileError()));
        }
    }

    private void delayIfInjected() throws InterruptedException {
        final long delayNanos = nextJobDelayNanos.getAndSet(0);
        if (delayNanos > 0)
            Thread.sleep(delayNanos / 1_000_000, (int) (delayNanos % 1_000_000));
    }

    /**
     * Work for the solver thread.
     *
     * @param action   what the solver thread runs
     * @param isBatch  whether the job solves a batch, which a new start drops from the queue
     * @param onCancel what runs instead of the action when the job is dropped
     */
    private record Job(Runnable action, boolean isBatch, Runnable onCancel) {
        private static final Runnable NOTHING_TO_CANCEL = () -> {
        };

        static Job of(Runnable action) {
            return new Job(action, false, NOTHING_TO_CANCEL);
        }

        static Job of(Runnable action, Runnable onCancel) {
            return new Job(action, false, onCancel);
        }

        static Job ofBatch(Runnable action, Runnable onCancel) {
            return new Job(action, true, onCancel);
        }

        void cancel() {
            onCancel.run();
        }
    }
}
