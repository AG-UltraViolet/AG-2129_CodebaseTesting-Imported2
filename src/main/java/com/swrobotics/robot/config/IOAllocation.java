// src/main/java/com/swrobotics/robot/config/IOAllocation.java
package com.swrobotics.robot.config;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.hardware.core.CoreCANdle;

public final class IOAllocation {
    public static final class CAN {
        public static final String kPort0 = "port0";
        public static final String kPort1 = "port1";
        public static final String kPort2 = "port2";
        public static final String kPort3 = "port3";
        public static final String kPort4 = "port4";

        public static final String kSwerveBus = kPort0;
        public static final String kSuperstructureBus = kPort1;

        public static final SwerveIDs kSwerveFL = new SwerveIDs(1, 2, 3, kSwerveBus);
        public static final SwerveIDs kSwerveFR = new SwerveIDs(4, 5, 6, kSwerveBus);
        public static final SwerveIDs kSwerveBL = new SwerveIDs(7, 8, 9, kSwerveBus);
        public static final SwerveIDs kSwerveBR = new SwerveIDs(10, 11, 12, kSwerveBus);
        public static final CanId kGyro = new CanId(13, kSwerveBus);

        // Elevator (2x Kraken X60)
        public static final CanId kElevatorLeader = new CanId(20, kSuperstructureBus);
        public static final CanId kElevatorFollower = new CanId(21, kSuperstructureBus);

        // Turret / Shooter / Slide / Intake
        public static final CanId kTurretMotor = new CanId(22, kSuperstructureBus);
        public static final CanId kTurretEncoder = new CanId(23, kSuperstructureBus);
        public static final CanId kShooterTop = new CanId(24, kSuperstructureBus);
        public static final CanId kShooterBottom = new CanId(25, kSuperstructureBus);
        public static final CanId kShooterHood = new CanId(26, kSuperstructureBus);
        public static final CanId kSlideMotor = new CanId(29, kSuperstructureBus);
        public static final CanId kIntakeRoller = new CanId(30, kSuperstructureBus);
        public static final CanId kIntakeCanRange = new CanId(31, kSuperstructureBus);

        // LEDs (CANdle on superstructure bus; placeholder ID 32)
        public static final CanId kCandle = new CanId(32, kSuperstructureBus);
    }

    public static final class SwerveIDs {
        public final CanId drive, turn, encoder;

        public SwerveIDs(int drive, int turn, int encoder, String bus) {
            this.drive = new CanId(drive, bus);
            this.turn = new CanId(turn, bus);
            this.encoder = new CanId(encoder, bus);
        }
    }

    public static final class CanId {
        private final int id;
        private final String bus;

        public CanId(int id, String bus) {
            this.id = id;
            this.bus = bus;
        }

        public int id() { return id; }
        public String bus() { return bus; }

        public TalonFX createTalonFX() { return new TalonFX(id, new CANBus(bus)); }
        public TalonFXS createTalonFXS() { return new TalonFXS(id, new CANBus(bus)); }
        public CANcoder createCANcoder() { return new CANcoder(id, new CANBus(bus)); }
        public CANrange createCANrange() { return new CANrange(id, new CANBus(bus)); }
        public Pigeon2 createPigeon2() { return new Pigeon2(id, new CANBus(bus)); }
        public CoreCANdle createCoreCANdle() { return new CoreCANdle(id, new CANBus(bus)); }
    }
}