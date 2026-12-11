package com.dji.variablespeed_spiral;
import static android.content.ContentValues.TAG;

import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;

import java.util.concurrent.atomic.AtomicBoolean;

import dji.common.error.DJIError;
import dji.common.flightcontroller.virtualstick.FlightControlData;
import dji.common.flightcontroller.virtualstick.FlightCoordinateSystem;
import dji.common.flightcontroller.virtualstick.RollPitchControlMode;
import dji.common.flightcontroller.virtualstick.VerticalControlMode;
import dji.common.flightcontroller.virtualstick.YawControlMode;
import dji.common.gimbal.Rotation;
import dji.common.gimbal.RotationMode;
import dji.common.util.CommonCallbacks;
import dji.sdk.base.BaseProduct;
import dji.sdk.flightcontroller.FlightController;
import dji.sdk.gimbal.Gimbal;
import dji.sdk.products.Aircraft;
import dji.sdk.remotecontroller.RemoteController;
import dji.sdk.sdkmanager.DJISDKManager;

public class DroneHelper {//setVerticalModeToVelocityで制御モードにした後にsendMovementCommandで制御データを送信
    private static final int GIMBAL_FORWARD = 0;
    private static final int GIMBAL_DOWN = 1;
    private int gimbalAction;

    private FlightController flightController;
    private RemoteController remoteController;

    private volatile boolean isSpiralRunning = false;

    private static final float DEFAULT_DT_SEC = 0.1f; // 制御周期 [s]（基本固定）

    public DroneHelper() {
        gimbalAction = GIMBAL_FORWARD;
    }

    //flightcontrollerの取得
    public void init() {
        initFlightController();
    }

    private void initFlightController() {
        BaseProduct product = DJISDKManager.getInstance().getProduct();
        if (!(product instanceof Aircraft)) return;
        Aircraft aircraft = (Aircraft) product;
        flightController = aircraft.getFlightController();
        remoteController = aircraft.getRemoteController();

        if (flightController == null) {
            Log.e(TAG, "FlightController is null");
            return;
        }
        Log.i(TAG, "FlightController initialized");
    }

    public FlightController getFC() {
        BaseProduct product = DJISDKManager.getInstance().getProduct();
        if (product instanceof Aircraft) {
            return ((Aircraft) product).getFlightController();
        }
        return null;
    }

    // onDestroyの代わり　Activity（画面）が完全に破棄されるときに呼ばれる後片付け用の処理
    public void release() {
        if (flightController != null) {
            flightController.setStateCallback(null);
            flightController = null;
        }
        Log.i("DroneHelper", "Resources released");
    }
    public void setVerticalModeToVelocity() {//飛行コントローラの取得及びコントローラの制御モードの設定　すべての各制御モード(垂直、ヨー、ロールピッチ)が指定可能なモード
        //Enter virtual stick mode with some default settings
        FlightController flightController = getFC();
        if (flightController == null) {
            Log.e("DroneHelper", "setVerticleModeToVelocity failed: Can't fetch FC");
            return;
        }
        flightController.setVerticalControlMode(VerticalControlMode.VELOCITY);//速度の制御ができるモードにしている
        flightController.setYawControlMode(YawControlMode.ANGULAR_VELOCITY);
        flightController.setRollPitchControlMode(RollPitchControlMode.VELOCITY);
        flightController.setRollPitchCoordinateSystem(FlightCoordinateSystem.BODY);

        flightController.setVirtualStickModeEnabled(true, new CommonCallbacks.CompletionCallback() {
            @Override
            public void onResult(DJIError djiError) {
                if (djiError == null) {
                    Log.d("DroneHelper", "Virtual Stick Mode successfully set");
                } else {
                    Log.e("DroneHelper", "Virtual Stick Mode set failed: " + djiError.getDescription());
                }
            }
        });
    }


    public boolean setVerticalModeToAbsoluteHeight() {//AbsoluteHeight=絶対距離、指定高度を維持し制御を行うモード
        FlightController flightController = getFC();
        if (flightController == null) {
            Log.e("DroneHelper", "setVerticalModeToAbsoluteHeight failed: Can't fetch FC");
            return false;
        }
        flightController.setVerticalControlMode(VerticalControlMode.POSITION);
        flightController.setYawControlMode(YawControlMode.ANGULAR_VELOCITY);
        flightController.setRollPitchControlMode(RollPitchControlMode.VELOCITY);
        flightController.setRollPitchCoordinateSystem(FlightCoordinateSystem.BODY);

        flightController.setVirtualStickModeEnabled(true, new CommonCallbacks.CompletionCallback() {
            @Override
            public void onResult(DJIError djiError) {
                if (djiError == null) {
                    Log.d("DroneHelper", "Virtual Stick Mode successfully set");
                } else {
                    Log.e("DroneHelper", "Virtual Stick Mode set failed: " + djiError.getDescription());
                }
            }
        });
        return true;
    }


    public boolean sendMovementCommand(FlightControlData flightControlData) {//制御データ(前進、後退、左右の旋回）の送信(ここでは送信だけ、数値の指定はmoveVxVyYawrateVzで行う)
        FlightController flightController = getFC();//飛行コントローラ情報を取得
        if (flightController == null) {
            Log.e("DroneHelper", "sendMovementCommand failed: Can't fetch FC");
            return false;
        }
        flightController.setVirtualStickAdvancedModeEnabled(true);
        flightController.sendVirtualStickFlightControlData(flightControlData, djiError -> {
            if (djiError != null) {
                Log.e("DroneHelper", "sendMovementCommand failed: " + djiError.getDescription());
            }
        });
        return true;
    }

    //離陸
    public void takeoff() {
        FlightController fc = getFC();
        if (fc == null) return;

        fc.startTakeoff(error -> {
            if (error != null) {
                Log.e(TAG, "Takeoff error: " + error.getDescription());
            } else {
                Log.i(TAG, "Takeoff success");
            }
        });
    }

    //ドローンが指定した高度まで上がるのを監視して、到達したら次の処理を実行するコード
    public void waitForTakeoff(float targetAlt, Runnable onReached) {

        FlightController fc = getFC();
        if (fc == null) return;

        Handler handler = new Handler(Looper.getMainLooper());

        Runnable checker = new Runnable() {
            @Override
            public void run() {

                float currentAlt =
                        fc.getState().getAircraftLocation().getAltitude();

                Log.i(TAG, "Current Alt: " + currentAlt);

                if (currentAlt >= targetAlt) {

                    // 停止
                    FlightControlData stop =
                            new FlightControlData(0, 0, 0, 0);

                    fc.sendVirtualStickFlightControlData(stop, null);

                    handler.post(onReached);

                } else {

                    // 上昇
                    FlightControlData up =
                            new FlightControlData(
                                    0,
                                    0,
                                    0,
                                    1.0f
                            );

                    fc.sendVirtualStickFlightControlData(up, error -> {
                        if (error != null) {
                            Log.e(TAG, error.getDescription());
                        }
                    });

                    handler.postDelayed(this, 200);
                }
            }
        };

        handler.post(checker);
    }

    //軌道の停止処理
    public void stopSpiralSafely(Runnable onStopped) {

        FlightController fc = getFC();
        if (fc == null) return;

        fc.sendVirtualStickFlightControlData(
                new FlightControlData(0f, 0f, 0f, 0f),
                null
        );

        fc.setVirtualStickModeEnabled(false, err -> {
            new Handler(Looper.getMainLooper()).postDelayed(() -> {
                if (onStopped != null) onStopped.run();
            }, 500);
        });
    }

    //着陸処理
    public void land() {
        FlightController fc = getFC();
         if (fc == null) return;
         fc.startLanding(djiError -> {
             if (djiError != null) {
                 Log.e(TAG, "Landing failed: " + djiError.getDescription());
             } else {
                 Log.i(TAG, "Landing started");
             }
         });
    }

    // ============================================================================================
    // 緊急解除メソッド アプリ操作をやめてコンローラに操作を戻す　emergencyボタンに設置する
    // ============================================================================================
    public void emergencyGiveBackToRc() {

        isSpiralRunning = false; // ← これもDroneHelperに移すのが理想

        FlightController fc = getFC();
        if (fc == null) return;

        fc.setVirtualStickModeEnabled(false, djiError -> {
            if (djiError != null) {
                Log.e("DroneHelper", "Failed to disable virtual stick: " + djiError.getDescription());
            } else {
                Log.i("DroneHelper", "Virtual stick disabled → RC control restored");

                fc.sendVirtualStickFlightControlData(
                        new FlightControlData(0f, 0f, 0f, 0f),
                        null
                );
            }
        });
    }

    // =====================================================================
    // ここからフライト停止（着陸）着陸ボタンに設置する、どのような動作中でも着陸する
    // ======================================================================
    public void stopAutoFlight() {
        new Thread(() -> {
            BaseProduct product = DJISDKManager.getInstance().getProduct();
            if (!(product instanceof Aircraft) || !product.isConnected()) {
                Log.e(TAG, "No aircraft connected");
                return;
            }

            Aircraft aircraft = (Aircraft) product;
            FlightController flightController = aircraft.getFlightController();

            if (flightController == null) {
                Log.e(TAG, "FlightController is null");
                return;
            }

            try {
                // ===== 1. 仮想スティック中なら停止 =====
                flightController.sendVirtualStickFlightControlData(
                        new FlightControlData(0f, 0f, 0f, 0f),
                        null
                );

                // ===== 2. 着陸 =====
                flightController.startLanding(djiError -> {
                    if (djiError != null) {
                        Log.e(TAG, "Landing error: " + djiError.getDescription());
                    } else {
                        Log.i(TAG, "Landing command sent by stopAutoFlight");
                    }
                });

                // 着陸完了まで待機（環境に応じて調整）
                Thread.sleep(10000);

                // ===== 3. 仮想スティック無効化 =====
                flightController.setVirtualStickModeEnabled(false, djiError -> {
                    if (djiError != null) {
                        Log.e(TAG, "Disable virtual stick failed: " + djiError.getDescription());
                    } else {
                        Log.i(TAG, "Virtual stick disabled by stopAutoFlight");
                    }
                });

            } catch (InterruptedException e) {
                Log.e(TAG, "stopAutoFlight thread interrupted: " + e.getMessage());
            }
        }).start();
    }

    // ============================================================
    // ★ ここから螺旋飛行(速度増加版)
    // ============================================================
    public void startSpiralFlightVariable(
            float targetAltitude,
            float spiralTotalTime,
            float angularSpeed,
            float maxHSpeed,
            float radialSpeed,
            AtomicBoolean isClamping,
            Runnable onFinish
    ) {
        if (flightController == null) {
            Log.e(TAG, "FlightController is null");
            return;
        }

        if (isSpiralRunning) {
            Log.w(TAG, "Spiral already running");
            return;
        }

        isSpiralRunning = true;

        if (!flightController.getState().isFlying()) {
            takeoff();
        }

        flightController.setRollPitchControlMode(RollPitchControlMode.VELOCITY);
        flightController.setYawControlMode(YawControlMode.ANGULAR_VELOCITY);
        flightController.setVerticalControlMode(VerticalControlMode.VELOCITY);
        flightController.setRollPitchCoordinateSystem(FlightCoordinateSystem.GROUND);

        flightController.setVirtualStickModeEnabled(true, err -> {
            if (err != null) {
                Log.e("DroneHelper", "VStick error: " + err.getDescription());
                isSpiralRunning = false;
                return;
            }

            waitForTakeoff(targetAltitude, ()  -> {

                new Thread(() -> {
                    boolean hasReachedMaxSpeed = false; // 追加：一度だけログを出すため

                    double theta = 0.0;
                    double r = 0.0;

                    long startTime = SystemClock.elapsedRealtime();

                    while (isSpiralRunning) {

                        double t = (SystemClock.elapsedRealtime() - startTime) / 1000.0;
                        if (t >= spiralTotalTime) break;

                    // ===== 速度一定でない螺旋 =====

                        double dtheta_dt = angularSpeed;
                        double dr_dt = radialSpeed;

                        double vx = dr_dt * Math.cos(theta) - r * dtheta_dt * Math.sin(theta);
                        double vy = dr_dt * Math.sin(theta) + r * dtheta_dt * Math.cos(theta);

                    // 数値誤差確認用（ほぼVになる）
                        double v = Math.sqrt(vx*vx + vy*vy);

                        if (v > maxHSpeed) {

                        // ====== クリップが発生した瞬間（false -> true）だけUIとログ ======

                            if (isClamping.compareAndSet(false, true)) {

                                Log.w(TAG, String.format(
                                    "CLAMPING: v=%.2f > max=%.2f (t=%.2f, r=%.2f, theta=%.2f)",
                                    v, maxHSpeed, t, r, theta
                                ));

                            }

                            double scale =maxHSpeed / v;
                            vx *= scale;
                            vy *= scale;
                        }


                        //MAX_H_SPEED に初めて到達した瞬間だけログ
                        if (!hasReachedMaxSpeed) {
                            Log.w(TAG, String.format(
                                    "SPIRAL MAX SPEED REACHED: t=%.2f r=%.2f theta=%.2f v=%.2f max=%.2f",
                                    t, r, theta, v, maxHSpeed
                            ));
                            hasReachedMaxSpeed = true;
                        }

                        float pitch = (float) vx;
                        float roll  = (float) vy;
                        float yawRate = 0.0f;
                        float vertical = 0.0f;

                        FlightControlData controlData = new FlightControlData(pitch, roll, yawRate, vertical);

                        flightController.sendVirtualStickFlightControlData(controlData, sendErr-> {
                            if (err != null) {
                                Log.e(TAG, "sendVStick error: " + err.getDescription());
                            }
                        });

                        try {
                            Thread.sleep((long) (DEFAULT_DT_SEC * 1000));
                        } catch (InterruptedException e) {
                            break;
                        }

                        t += DEFAULT_DT_SEC;
                        theta += dtheta_dt * DEFAULT_DT_SEC;
                        r += dr_dt * DEFAULT_DT_SEC;
                    }
                    isSpiralRunning = false;

                    if (onFinish != null) {
                        onFinish.run();
                    }
                }).start();
            });
        });
    }


    //速度のみの指定となっているが繰り返し呼び出すことやタイミングを考慮すれば時間的な制御可能
    public void moveVxVyYawrateVz(float forward, float right, float yawRate, float up) {//上昇速度設定可能 単位はm/s
        sendMovementCommand(new FlightControlData(right, forward, yawRate, up));
    }

    public boolean moveVxVyYawrateHeight(float forward, float right, float yawRate, float height) {//上昇高度の設定可能
        return sendMovementCommand(new FlightControlData(right, forward, yawRate, height));
    }

//ジンバルの設定//////
    public Gimbal fetchGimbal() {
        BaseProduct product = DJISDKManager.getInstance().getProduct();
        if (product == null) {
            return null;
        }

        return product.getGimbal();
    }

    public boolean setGimbalPitchDegree(float pitchAngleDegree) {//ジンバル角度の設定
        Gimbal gimbal = fetchGimbal();
        if (gimbal == null) {
            Log.e("DroneHelper", "setGimbalPitchDegree failed: Can't fetch gimbal");
            return true;
        }
        Rotation rotation = new Rotation.Builder().pitch(pitchAngleDegree)
                .mode(RotationMode.ABSOLUTE_ANGLE)
                .build();
        gimbal.rotate(rotation, new CommonCallbacks.CompletionCallback() {
            @Override
            public void onResult(DJIError djiError) {
                if (djiError != null) {
                    Log.e("DroneHelper", "setGimbalPitchDegree failed: " + djiError.getDescription());
                }
            }
        });
        return false;
    }

    public void toggleGimbal() {//ジンバルが前向いてたら下に、下向いてたら前を向かせる
        if (gimbalAction == GIMBAL_FORWARD) {
            if (setGimbalPitchDegree(0.0f)) {
                Log.e("DroneHelper", "Gimbal Action failed");
            }
            gimbalAction = GIMBAL_DOWN;
        } else {
            if (setGimbalPitchDegree(-65.0f)) {
                Log.e("DroneHelper", "Gimbal Action failed");
            }
            gimbalAction = GIMBAL_FORWARD;
        }
    }

}
