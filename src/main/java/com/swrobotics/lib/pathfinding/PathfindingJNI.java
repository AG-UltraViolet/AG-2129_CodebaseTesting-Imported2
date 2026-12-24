package com.swrobotics.lib.pathfinding;

import org.wpilib.system.Filesystem;
import org.wpilib.framework.RobotBase;

import java.io.File;
import java.nio.file.Path;

public final class PathfindingJNI {
    // Name of the Rust crate containing the pathfinder
    private static final String LIBRARY_NAME = "pathfinding_jni";

    static {
        RuntimeType type = RuntimeType.getCurrent();
        Path p = type.getLibraryPath();
        System.out.println("Pathfinding JNI path is " + p.toAbsolutePath());

        File libFile = p.toFile();
        if (!libFile.exists()) {
            System.err.println("CRITICAL: Pathfinding JNI library missing at: " + libFile.getAbsolutePath());
        }

        try {
            System.load(libFile.getAbsolutePath());
        } catch (UnsatisfiedLinkError e) {
            if (type != RuntimeType.ROBORIO && type != RuntimeType.SYSTEMCORE) {
                System.err.println("Failed to load Pathfinding JNI library. Make sure the library is built using 'cargo zigbuild --release --target aarch64-unknown-linux-gnu'.");
            }
            throw e;
        }
    }

    // Native C-ABI functions implemented in src/main/rust/lib.rs
    public static native long newObstacleList();
    public static native void addCircle(long obsHandle, double posX, double posY, double radius);
    public static native void addPolygon(long obsHandle, double[] vertices);

    // Takes ownership of the obstacle list handle - do not reuse afterward!
    public static native long buildEnvironment(long obsHandle, double avoidanceRadius);

    // Returns null if path is unreachable or not found
    public static native double[] findPath(long envHandle, double startX, double startY, double[] goals);

    public static native double[] getDebugData(long envHandle);
    public static native double[] debugFindSafe(long envHandle, double startX, double startY);

    private enum RuntimeType {
        ROBORIO {
            @Override
            Path getLibraryPath() {
                return Filesystem.getDeployDirectory().toPath().resolve("libpathfinding_jni_roborio.so");
            }
        },
        SYSTEMCORE {
            @Override
            Path getLibraryPath() {
                return Filesystem.getDeployDirectory().toPath().resolve("libpathfinding_jni_systemcore.so");
            }
        },
        SIMULATION_WINDOWS {
            @Override
            Path getLibraryPath() {
                return Filesystem.getDeployDirectory().toPath().resolve("libpathfinding_jni_windows.dll");
            }
        },
        SIMULATION_LINUX {
            @Override
            Path getLibraryPath() {
                return Filesystem.getDeployDirectory().toPath().resolve("libpathfinding_jni_linux_x86_64.so");
            }
        };

        abstract Path getLibraryPath();

        static RuntimeType getCurrent() {
            String os = System.getProperty("os.name", "").toLowerCase();
            String arch = System.getProperty("os.arch", "").toLowerCase();

            // Check if running on real physical hardware vs local desktop simulation
            if (RobotBase.isReal()) {
                // SystemCore runs 64-bit ARM (aarch64), roboRIO runs 32-bit ARM (arm)
                if (arch.contains("aarch64") || arch.contains("arm64")) {
                    return SYSTEMCORE;
                }
                return ROBORIO;
            }

            // Desktop Simulation Environments
            if (os.contains("win")) {
                return SIMULATION_WINDOWS;
            } else {
                // Linux / macOS simulation
                if (arch.contains("aarch64") || arch.contains("arm64")) {
                    return SYSTEMCORE;
                }
                return SIMULATION_LINUX;
            }
        }
    }
}