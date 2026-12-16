/*
 * Copyright (C) 2026 Olsc <OlscStudio@outlook.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.orb.slam2s.ui;

import android.app.AlertDialog;
import android.content.ComponentCallbacks2;
import android.content.Context;
import android.graphics.Point;
import android.graphics.Rect;
import android.opengl.GLSurfaceView;
import android.hardware.camera2.CameraCharacteristics;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.format.Formatter;
import android.util.Log;
import android.view.MotionEvent;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.RelativeLayout;
import android.widget.TextView;
import android.widget.Toast;

import android.view.ViewGroup;

import androidx.activity.ComponentActivity;
import androidx.activity.OnBackPressedCallback;
import androidx.annotation.NonNull;
import androidx.core.content.ContextCompat;
import androidx.core.graphics.Insets;
import androidx.core.view.ViewCompat;
import androidx.core.view.WindowCompat;
import androidx.core.view.WindowInsetsCompat;
import androidx.core.view.WindowInsetsControllerCompat;

import com.orb.slam2s.ipc.MenthaAR;
import com.orb.slam2s.R;
import com.orb.slam2s.camera.CameraPreviewView;
import com.orb.slam2s.camera.CameraResolution;
import com.orb.slam2s.graphics.AspectGLSurfaceView;
import com.orb.slam2s.graphics.DisplayCorrection;
import com.orb.slam2s.graphics.GlbModelRenderer;
import com.orb.slam2s.util.FpsCalculator;
import com.orb.slam2s.util.AutoStartHelper;
import com.orb.slam2s.util.MapManager;
import com.orb.slam2s.util.TouchGestureHelper;


import java.text.SimpleDateFormat;
import java.io.File;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

// SLAM AR 主控制 Activity（调度相机、3D 模型渲染、3DOF 追踪、地图管理与交互控制）
// 由 AndroidManifest.xml 注册并在运行时通过 Intent 启动
@SuppressWarnings("unused")
public class MainActivity extends ComponentActivity
        implements CameraPreviewView.FrameListener, CameraPreviewView.DisplayCorrectionListener {

    private static final String TAG = "MainActivity";

    private CameraPreviewView mCameraPreviewView;
    private AspectGLSurfaceView mArObjectView;

    private MenthaAR mMenthaAR;
    private MapManager mMapManager;
    private TouchGestureHelper mTouchHelper;
    private GlbModelRenderer mModelRenderer;

    private FpsCalculator mFpsCalculator;
    private TextView mFpsTextView;
    private TextView mTextMapStats;
    private Button mBtnCreateArObject;
    private Button mBtnSaveMap;
    private Button mBtnLoadMap;
    private Button mBtnMapList;
    private Button mBtnTogglePointCloud;
    private Button mBtnToggleCameraPreview;
    private Button mBtnSwitchCamera;
    private Button mBtnMirrorVertical;
    private Button mBtnMirrorHorizontal;
    private Button mBtnReverseSensor;
    private Button mBtn3DofCube;
    private CandyDockLayout mDock;
    private CandyMenu mMenu;

    private final Handler mUiHandler = new Handler(Looper.getMainLooper());
    private boolean mInitToastShown = false;

    // 地图统计轮询（1 Hz），只在 onResume 与 onPause 之间运行。
    private final Runnable mMapStatsUpdater = new Runnable() {
        @Override
        public void run() {
            // 未连接时保留上次文案，不将界面数值清零
            if (mMenthaAR != null && mMenthaAR.isConnected() && mTextMapStats != null) {
                MenthaAR.MapStats stats = mMenthaAR.getMapStats();
                final String statsText = getString(R.string.map_stats_format,
                        stats.keyFrames, stats.mapPoints, stats.hasPlane
                                ? getString(R.string.map_stats_plane_yes)
                                : getString(R.string.map_stats_plane_no));
                runOnUiThread(() -> mTextMapStats.setText(statsText));
            }
            mUiHandler.postDelayed(this, 1000);
        }
    };

    private static final String KEY_3DOF_MODE = "is_3dof_mode";

    // 3DOF 传感器方向反向的持久化配置
    private static final String PREFS_3DOF = "camera_3dof_settings";
    // 键名带版本，历史保存的关闭状态不会覆盖新默认值
    private static final String PREF_SENSOR_REVERSE = "sensor_reverse_default_on";
    // 点云显示默认开启；键名带版本，历史保存的状态不覆盖新默认值
    private static final String PREF_POINT_CLOUD = "point_cloud_visible_default_on";

    // 虚拟摇杆
    private VirtualJoystickView mJoystickView;

    // 辅助定位状态（传感器与融合由 SDK 持有，本类仅保存 UI 开关）
    private boolean mIs3DofMode = true;
    private boolean mPoseAssistAvailable = false;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Log.d(TAG, "onCreate: 初始化 SLAM 主界面");

        computeScreenResolution();

        setContentView(R.layout.ar_ui_content);
        initViewsAndServices();

        // 恢复进程被回收前的用户状态（如 3DOF 模式）
        if (savedInstanceState != null && savedInstanceState.containsKey(KEY_3DOF_MODE)) {
            mIs3DofMode = savedInstanceState.getBoolean(KEY_3DOF_MODE, true);
        }

        getOnBackPressedDispatcher().addCallback(this, new OnBackPressedCallback(true) {
            @Override
            public void handleOnBackPressed() {
                showExitConfirmDialog();
            }
        });
    }

    private void showExitConfirmDialog() {
        if (isFinishing() || isDestroyed()) return;
        new AlertDialog.Builder(this)
                .setTitle(R.string.dialog_exit_title)
                .setMessage(R.string.dialog_exit_message)
                .setPositiveButton(R.string.action_exit, (dialog, which) -> {
                    Log.d(TAG, "用户确认退出应用");
                    finish();
                })
                .setNegativeButton(R.string.button_cancel, null)
                .show();
    }

    @SuppressWarnings("deprecation")
    private void computeScreenResolution() {
        WindowManager wm = (WindowManager) getSystemService(Context.WINDOW_SERVICE);
        if (wm == null) return;

        Point size = new Point();
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            Rect bounds = wm.getCurrentWindowMetrics().getBounds();
            size.x = bounds.width();
            size.y = bounds.height();
        } else {
            wm.getDefaultDisplay().getRealSize(size);
        }

        int screenWidth = size.x;
        int screenHeight = size.y;
        Log.d(TAG, "屏幕分辨率: " + screenWidth + "x" + screenHeight);

        CameraResolution.computeOptimal(screenWidth, screenHeight);
        Log.d(TAG, "选择相机分辨率: " + CameraResolution.width + "x" + CameraResolution.height);
    }

    private File getSlamDir() {
        File dir = getExternalFilesDir("SLAM");
        return dir != null ? dir : new File(getFilesDir(), "SLAM");
    }

    private void initViewsAndServices() {
        WindowCompat.setDecorFitsSystemWindows(getWindow(), false);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        WindowInsetsControllerCompat controller = WindowCompat.getInsetsController(getWindow(), getWindow().getDecorView());
        controller.setAppearanceLightNavigationBars(false);
        controller.setAppearanceLightStatusBars(false);

        setupWindowInsets();

        mMenthaAR = new MenthaAR(this);
        // 先把持久化的点云开关写入 SDK 缓存，连接时随其它配置一次性下发
        mMenthaAR.setPointCloudVisible(isPointCloudVisibleEnabled());
        mMapManager = new MapManager(this);

        // SDK 回调：连接就绪后同步配置；每产出一帧结果就让两个按需渲染的 GL 视图重绘一次
        mMenthaAR.setListener(new MenthaAR.Listener() {
            @Override
            public void onReady() {
                runOnUiThread(() -> {
                    applyPoseAssistConfig();
                    // 服务重启/重连后按钮文案与 SDK 实际下发的状态对齐
                    if (mMenthaAR != null) {
                        updatePointCloudButton(mMenthaAR.isPointCloudVisible());
                    }
                    if (!mInitToastShown) {
                        mInitToastShown = true;
                        showToast(getString(R.string.slam_init_complete));
                    }
                });
            }

            @Override
            public void onBindFailed() {
                if (isFinishing() || isDestroyed()) return;
                showServiceBlockedDialog();
            }

            @Override
            public void onDisconnected() {
                // 服务进程被杀或绑定被拒绝时提示用户，防止出现摄像头正常而 AR 不动的无声失败
                Log.w(TAG, "SLAM 服务连接断开");
                if (isFinishing() || isDestroyed()) return;
                mUiHandler.post(() -> {
                    if (!isFinishing() && !isDestroyed()) {
                        showToast(getString(R.string.slam_connection_lost));
                    }
                });
            }

            @Override
            public void onTrackingResult() {
                if (mCameraPreviewView != null) mCameraPreviewView.requestRender();
                onHoldViewUpdated();
            }

            @Override
            public void onHoldViewUpdated() {
                final GlbModelRenderer renderer = mModelRenderer;
                if (renderer != null) renderer.requestRender();
            }
        });

        mCameraPreviewView = findViewById(R.id.my_fake_glsurface_view);
        mCameraPreviewView.setVisibility(View.VISIBLE);
        mCameraPreviewView.setFrameListener(this);
        mCameraPreviewView.setDisplayCorrectionListener(this);
        mCameraPreviewView.setMenthaAR(mMenthaAR);
        mCameraPreviewView.init();

        mTouchHelper = new TouchGestureHelper(this);

        mBtn3DofCube = findViewById(R.id.btn_3dof_cube);
        if (mBtn3DofCube != null) {
            mBtn3DofCube.setOnClickListener(v -> toggle3DofMode());
        }

        init3DofControls();
        initFilamentModel();

        View touchView = findViewById(R.id.touch_panel);
        touchView.setClickable(true);
        touchView.setOnTouchListener((v, event) -> {
            boolean handled = mTouchHelper.handleTouchEvent(event);
            if (event.getAction() == MotionEvent.ACTION_UP) {
                v.performClick();
            }
            return handled;
        });

        touchView.setOnClickListener(v -> {
            if (mCameraPreviewView != null) {
                Log.d(TAG, "onClick: Camera2 自动对焦");
                mCameraPreviewView.autoFocusCenter();
            }
        });

        mFpsTextView = findViewById(R.id.text_fps);
        mTextMapStats = findViewById(R.id.text_map_stats);
        mFpsCalculator = new FpsCalculator();

        startMapStatsUpdater();

        mBtnCreateArObject = findViewById(R.id.btn_create_ar_object);
        mBtnSaveMap = findViewById(R.id.btn_save_map);
        mBtnLoadMap = findViewById(R.id.btn_load_map);
        mBtnMapList = findViewById(R.id.btn_map_list);

        mBtnCreateArObject.setOnClickListener(v -> {
            Log.d(TAG, "点击按钮：创建 AR 物体");
            showToast(getString(R.string.hint_request_sent));
            if (mCameraPreviewView != null) {
                mCameraPreviewView.requestPlaneDetection();
            }
        });

        mBtnSaveMap.setOnClickListener(v -> showSaveMapDialog());
        mBtnLoadMap.setOnClickListener(v -> showMapListDialog(false));

        if (mBtnMapList != null) {
            mBtnMapList.setOnClickListener(v -> showMapListDialog(true));
        }

        mBtnTogglePointCloud = findViewById(R.id.btn_toggle_pointcloud);
        if (mBtnTogglePointCloud != null) {
            mBtnTogglePointCloud.setOnClickListener(v -> togglePointCloudDisplay());
            updatePointCloudButton(isPointCloudVisibleEnabled());
        }

        mBtnToggleCameraPreview = findViewById(R.id.btn_toggle_camera_preview);
        if (mBtnToggleCameraPreview != null) {
            mBtnToggleCameraPreview.setOnClickListener(v -> toggleCameraPreview());
            updateCameraPreviewButton(mCameraPreviewView == null || mCameraPreviewView.isCameraPreviewEnabled());
        }

        mBtnSwitchCamera = findViewById(R.id.btn_switch_camera);
        if (mBtnSwitchCamera != null) {
            mBtnSwitchCamera.setOnClickListener(v -> switchCamera());
            mBtnSwitchCamera.setOnLongClickListener(v -> {
                showCameraSelectDialog();
                return true;
            });
        }

        initMirrorControls();

        Button btnGroupAr = findViewById(R.id.btn_group_ar);
        if (btnGroupAr != null) {
            btnGroupAr.setOnClickListener(v -> toggleExclusiveMenu(R.id.group_ar));
        }
        Button btnGroupMap = findViewById(R.id.btn_group_map);
        if (btnGroupMap != null) {
            btnGroupMap.setOnClickListener(v -> toggleExclusiveMenu(R.id.group_map));
        }
        Button btnGroupDisplay = findViewById(R.id.btn_group_display);
        if (btnGroupDisplay != null) {
            btnGroupDisplay.setOnClickListener(v -> toggleExclusiveMenu(R.id.group_display));
        }

        initJoystick();
        CandyTouch.attachAll(findViewById(R.id.action_panel));
        mDock = findViewById(R.id.dock);
        ViewGroup menuCard = findViewById(R.id.menu_card);
        ViewGroup groupAr = findViewById(R.id.group_ar);
        ViewGroup groupMap = findViewById(R.id.group_map);
        ViewGroup groupDisplay = findViewById(R.id.group_display);
        if (menuCard != null && groupAr != null && groupMap != null && groupDisplay != null) {
            mMenu = new CandyMenu(menuCard, new ViewGroup[]{groupAr, groupMap, groupDisplay});
        }
    }

    private void setupWindowInsets() {
        View rootView = findViewById(R.id.ar_ui_root);
        if (rootView == null) {
            rootView = findViewById(android.R.id.content);
        }
        if (rootView == null) return;

        ViewCompat.setOnApplyWindowInsetsListener(rootView, (v, windowInsets) -> {
            Insets insets = windowInsets.getInsets(
                    WindowInsetsCompat.Type.systemBars() | WindowInsetsCompat.Type.displayCutout()
            );

            // 动态避让虚拟摇杆（start + bottom）
            View joystickView = findViewById(R.id.joystick_view);
            if (joystickView != null && joystickView.getLayoutParams() instanceof ViewGroup.MarginLayoutParams) {
                ViewGroup.MarginLayoutParams lp = (ViewGroup.MarginLayoutParams) joystickView.getLayoutParams();
                int baseStart = (int) (14 * getResources().getDisplayMetrics().density);
                // 底部让出 Dock 的高度，摇杆整体位于 Dock 上方
                int baseBottom = (int) (72 * getResources().getDisplayMetrics().density);
                lp.setMarginStart(baseStart + insets.left);
                lp.bottomMargin = baseBottom + insets.bottom;
                joystickView.setLayoutParams(lp);
            }

            // 动态避让底部居中的操作 Dock（start + end + bottom）
            View actionPanel = findViewById(R.id.action_panel);
            if (actionPanel != null && actionPanel.getLayoutParams() instanceof ViewGroup.MarginLayoutParams) {
                ViewGroup.MarginLayoutParams lp = (ViewGroup.MarginLayoutParams) actionPanel.getLayoutParams();
                int baseEnd = (int) (12 * getResources().getDisplayMetrics().density);
                int baseBottom = (int) (12 * getResources().getDisplayMetrics().density);
                lp.setMarginStart(baseEnd + insets.left);
                lp.setMarginEnd(baseEnd + insets.right);
                lp.bottomMargin = baseBottom + insets.bottom;
                actionPanel.setLayoutParams(lp);
            }

            // 动态避让左上角 FPS/地图信息面板（left/start + top）
            View infoPanel = findViewById(R.id.info_panel);
            if (infoPanel != null && infoPanel.getLayoutParams() instanceof ViewGroup.MarginLayoutParams) {
                ViewGroup.MarginLayoutParams lp = (ViewGroup.MarginLayoutParams) infoPanel.getLayoutParams();
                int baseStart = (int) (12 * getResources().getDisplayMetrics().density);
                int baseTop = (int) (12 * getResources().getDisplayMetrics().density);
                lp.setMarginStart(baseStart + insets.left);
                lp.topMargin = baseTop + insets.top;
                infoPanel.setLayoutParams(lp);
            }

            return windowInsets;
        });
    }

    private void toggleExclusiveMenu(int groupId) {
        ViewGroup target = findViewById(groupId);
        boolean visible = mMenu != null && mMenu.isShowing(target);
        // 共用同一张菜单卡片：展开、变形切换、收起都在 CandyMenu 内完成
        if (mMenu != null && target != null) {
            mMenu.toggle(target);
        }
        // 分类按钮高亮当前展开的菜单组
        setHeaderActivated(R.id.btn_group_ar, !visible && groupId == R.id.group_ar);
        setHeaderActivated(R.id.btn_group_map, !visible && groupId == R.id.group_map);
        setHeaderActivated(R.id.btn_group_display, !visible && groupId == R.id.group_display);
        // 指示块流动到当前展开的分类，菜单收起时淡出
        if (mDock != null) {
            int tabId = groupId == R.id.group_ar ? R.id.btn_group_ar
                    : (groupId == R.id.group_map ? R.id.btn_group_map : R.id.btn_group_display);
            mDock.select(visible ? null : findViewById(tabId));
        }
    }

    private void setHeaderActivated(int id, boolean activated) {
        View header = findViewById(id);
        if (header != null) header.setActivated(activated);
    }

    private AlertDialog mServiceBlockedDialog;

    // 服务包已安装却绑定失败：多由厂商自启动管理拦截，无法通过运行时权限申请，需引导用户到设置中放行
    private void showServiceBlockedDialog() {
        if (mServiceBlockedDialog != null && mServiceBlockedDialog.isShowing()) return;
        mServiceBlockedDialog = new AlertDialog.Builder(this)
                .setMessage(getString(R.string.hint_service_blocked))
                .setPositiveButton(getString(R.string.action_open_settings), (d, w) -> openServiceSettings())
                .setNegativeButton(getString(R.string.button_cancel), null)
                .show();
    }

    // 按设备品牌跳转到自启动管理页，失败回退到服务包的应用详情页
    private void openServiceSettings() {
        final String pkg = mMenthaAR != null ? mMenthaAR.getServicePackage() : "com.mentha.ar";
        final String opened = AutoStartHelper.open(this, pkg);
        Log.i(TAG, "打开服务包设置页: " + opened);
    }

    private boolean mMapOperationInProgress;

    private boolean isMapOperationInProgress() {
        if (!mMapOperationInProgress) return false;
        showToast(getString(R.string.hint_map_operation_in_progress));
        return true;
    }

    private void showSaveMapDialog() {
        if (isMapOperationInProgress()) return;
        final EditText input = new EditText(this);
        input.setHint(getString(R.string.input_map_name));

        String defaultName = "map_" + new SimpleDateFormat("MMdd_HHmm", Locale.getDefault()).format(new Date());
        input.setText(defaultName);
        input.setSingleLine(true);
        input.setSelectAllOnFocus(true);
        input.setTextColor(ContextCompat.getColor(this, R.color.text_primary));
        input.setHintTextColor(ContextCompat.getColor(this, R.color.text_tertiary));
        final float density = getResources().getDisplayMetrics().density;
        // 输入框只保留主题默认的底部下划线，不额外加外框，与对话框边框不重叠
        input.setPadding(0, (int) (10 * density), 0, (int) (10 * density));
        // 外包一层容器，与对话框内容保持统一边距，不贴到圆角边缘
        final android.widget.FrameLayout inputBox = new android.widget.FrameLayout(this);
        final int boxH = (int) (24 * density);
        inputBox.setPadding(boxH, (int) (8 * density), boxH, (int) (4 * density));
        inputBox.addView(input, new android.widget.FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        new AlertDialog.Builder(this)
                .setTitle(getString(R.string.dialog_save_map))
                .setView(inputBox)
                .setPositiveButton(getString(R.string.btn_save), (dialog, which) -> {
                    String mapName = input.getText().toString().trim();
                    saveMap(mapName.isEmpty() ? defaultName : mapName);
                })
                .setNegativeButton(getString(R.string.button_cancel), null)
                .show();
    }

    private void saveMap(String mapName) {
        if (isMapOperationInProgress()) return;
        if (mMenthaAR == null || mapName.indexOf('/') >= 0 || mapName.indexOf('\\') >= 0) {
            showToast(getString(R.string.hint_map_save_failed));
            return;
        }
        String path = new File(new File(getSlamDir(), "maps"), mapName + ".bin").getPath();
        float[] objectState = mModelRenderer == null ? null : mModelRenderer.getObjectState();
        mMapOperationInProgress = true;
        mMenthaAR.saveMap(path, objectState, status -> {
            mMapOperationInProgress = false;
            if (isFinishing() || isDestroyed()) return;
            if (status == MenthaAR.MapStatus.SUCCESS) {
                showToast(getString(R.string.hint_map_saved, mapName));
            } else {
                showToast(getString(status == MenthaAR.MapStatus.UPDATE_SERVICE
                        ? R.string.hint_map_update_service : R.string.hint_map_save_failed));
            }
        });
    }

    private void loadMaps(List<String> paths, String singleMapName) {
        if (isMapOperationInProgress()) return;
        if (mMenthaAR == null) {
            showToast(getString(R.string.hint_map_load_failed));
            return;
        }
        mMapOperationInProgress = true;
        mMenthaAR.loadMaps(paths, (status, loadedPaths) -> {
            mMapOperationInProgress = false;
            if (isFinishing() || isDestroyed()) return;
            int loadedCount = loadedPaths.size();
            if (loadedCount > 0) restoreArObjectStates(loadedPaths);
            if (status == MenthaAR.MapStatus.UPDATE_SERVICE) {
                showToast(getString(R.string.hint_map_update_service));
            } else if (loadedCount == 0) {
                showToast(getString(R.string.hint_map_load_failed));
            } else if (loadedCount < paths.size()) {
                showToast(getString(R.string.hint_maps_partially_loaded, loadedCount, paths.size()));
            } else if (singleMapName != null) {
                showToast(getString(R.string.hint_map_loaded, singleMapName));
            } else {
                showToast(getResources().getQuantityString(R.plurals.hint_maps_loaded, loadedCount, loadedCount));
            }
        });
    }

    // 按 loadMaps 分配地图 ID 的顺序（0,1,2...）还原每张地图保存的 AR 物体缩放与方向
    private void restoreArObjectStates(List<String> paths) {
        if (mModelRenderer == null) return;
        mModelRenderer.clearObjectStates();
        for (int i = 0; i < paths.size(); i++) {
            mModelRenderer.setObjectStateForMap(i, MapManager.readArObjectState(paths.get(i)));
        }
    }

    private void showMapListDialog(final boolean showManage) {
        if (isMapOperationInProgress()) return;
        final ArrayList<MapManager.MapInfo> maps = mMapManager.getAllMaps();

        if (maps.isEmpty()) {
            showToast(getString(R.string.hint_no_maps));
            return;
        }

        String[] mapNames = new String[maps.size()];
        for (int i = 0; i < maps.size(); i++) {
            MapManager.MapInfo info = maps.get(i);
            mapNames[i] = info.name + " (" + Formatter.formatFileSize(this, info.fileSize) + ")";
        }

        if (!showManage) {
            final boolean[] checkedItems = new boolean[maps.size()];
            new AlertDialog.Builder(this)
                    .setTitle(getString(R.string.dialog_select_map))
                    .setMultiChoiceItems(mapNames, checkedItems, (dialog, which, isChecked) -> checkedItems[which] = isChecked)
                    .setPositiveButton(getString(R.string.action_load), (dialog, which) -> {
                        final List<String> paths = new ArrayList<>();
                        for (int i = 0; i < maps.size(); i++) {
                            if (checkedItems[i]) {
                                paths.add(getSlamDir().getAbsolutePath() + "/maps/" + maps.get(i).name + ".bin");
                            }
                        }
                        if (!paths.isEmpty()) loadMaps(paths, null);
                    })
                    .setNeutralButton(getString(R.string.button_cancel), null)
                    .show();
        } else {
            new AlertDialog.Builder(this)
                    .setTitle(getString(R.string.dialog_map_manage))
                    .setItems(mapNames, (dialog, which) -> {
                        final MapManager.MapInfo selectedMap = maps.get(which);
                        showMapOptionsDialog(selectedMap);
                    })
                    .setNegativeButton(getString(R.string.button_cancel), null)
                    .show();
        }
    }

    private void showMapOptionsDialog(final MapManager.MapInfo mapInfo) {
        String[] options = { getString(R.string.action_load), getString(R.string.action_delete),
                getString(R.string.action_view_details) };
        new AlertDialog.Builder(this)
                .setTitle(mapInfo.name)
                .setItems(options, (dialog, which) -> {
                    switch (which) {
                        case 0:
                            final String mapPath = getSlamDir().getAbsolutePath() + "/maps/" + mapInfo.name + ".bin";
                            loadMaps(java.util.Collections.singletonList(mapPath), mapInfo.name);
                            break;
                        case 1:
                            new AlertDialog.Builder(MainActivity.this)
                                     .setTitle(getString(R.string.dialog_confirm_delete))
                                    .setMessage(getString(R.string.dialog_confirm_delete_message, mapInfo.name))
                                    .setPositiveButton(getString(R.string.action_delete), (d, w) -> {
                                        if (mMapManager.deleteMap(mapInfo.name)) {
                                            showToast(getString(R.string.hint_map_deleted));
                                        } else {
                                            showToast(getString(R.string.hint_map_delete_failed));
                                        }
                                    })
                                    .setNegativeButton(getString(R.string.button_cancel), null)
                                    .show();
                            break;
                        case 2:
                            showMapDetails(mapInfo);
                            break;
                    }
                })
                .setNegativeButton(getString(R.string.button_back), null)
                .show();
    }

    private void showMapDetails(MapManager.MapInfo mapInfo) {
        String details = getString(R.string.map_details_name, mapInfo.name) + "\n" +
                getString(R.string.map_details_keyframes, mapInfo.keyFrames) + "\n" +
                getString(R.string.map_details_mappoints, mapInfo.mapPoints) + "\n" +
                getString(R.string.map_details_size, mapInfo.fileSize / 1024) + "\n" +
                getString(R.string.map_details_time, new SimpleDateFormat("yyyy-MM-dd HH:mm:ss",
                        Locale.getDefault()).format(new Date(mapInfo.createTime)))
                + "\n" +
                getString(R.string.map_details_plane, mapInfo.hasPlane ? getString(R.string.map_details_plane_yes)
                        : getString(R.string.map_details_plane_no));

        new AlertDialog.Builder(this)
                .setTitle(getString(R.string.dialog_map_details))
                .setMessage(details)
                .setPositiveButton(getString(R.string.button_ok), null)
                .show();
    }

    private void initFilamentModel() {
        Log.d(TAG, "initFilamentModel: 初始化原生 C++ GLB 渲染器");

        final AspectGLSurfaceView glRootView = findViewById(R.id.ar_object_view_gles2_obj);
        glRootView.setAspectRatio(CameraResolution.width, CameraResolution.height);
        mArObjectView = glRootView;

        mModelRenderer = GlbModelRenderer.newInstance()
                .setArObjectView(glRootView)
                .setMenthaAR(mMenthaAR)
                .setContext(this)
                .setModelPath("model.glb")
                .setInitSize(0.20f)
                .setDrawStateListener(shouldDraw -> runOnUiThread(() -> {
                    if (mJoystickView != null) {
                        mJoystickView.setVisibility(shouldDraw ? View.VISIBLE : View.GONE);
                    }
                }))
                .init(mTouchHelper);

        // 首帧尚未到达时先同步已有的显示矫正给 AR 层
        applyDisplayCorrection(mCameraPreviewView != null ? mCameraPreviewView.getDisplayCorrection() : null);
    }

    // 应用显示层矫正：更新 AR 视图宽高比与模型投影，与预览位图、点云保持同一变换。
    @Override
    public void onDisplayCorrectionChanged(DisplayCorrection correction) {
        applyDisplayCorrection(correction);
    }

    private void applyDisplayCorrection(DisplayCorrection correction) {
        if (correction == null) return;
        if (mArObjectView != null) {
            mArObjectView.setAspectRatio(correction.displayWidth, correction.displayHeight);
        }
        if (mModelRenderer != null) {
            mModelRenderer.setDisplayCorrection(correction);
        }
    }

    @Override
    protected void onPause() {
        Log.d(TAG, "onPause: 暂停摄像头视图");
        super.onPause();
        stopMapStatsUpdater();
        if (mCameraPreviewView != null) {
            mCameraPreviewView.disableView();
        }

        if (mModelRenderer != null) {
            mModelRenderer.onPause();
        }

        // 停止定位：内部解绑服务并释放共享内存，配置会在下次启动时自动重新下发
        if (mMenthaAR != null) {
            mMenthaAR.stop();
        }
    }

    @Override
    protected void onResume() {
        Log.d(TAG, "onResume: 准备启动");
        super.onResume();

        if (mModelRenderer != null) {
            mModelRenderer.onResume();
        }

        if (mMenthaAR != null) {
            if (mMenthaAR.isServiceInstalled()) {
                mMenthaAR.start();
            } else {
                showToast(getString(R.string.hint_service_missing));
            }
        }
        mCameraPreviewView.enableView();

        startMapStatsUpdater();
    }

    @Override
    protected void onSaveInstanceState(@NonNull Bundle outState) {
        super.onSaveInstanceState(outState);
        outState.putBoolean(KEY_3DOF_MODE, mIs3DofMode);
    }

    @Override
    public void onTrimMemory(int level) {
        super.onTrimMemory(level);
        Log.d(TAG, "onTrimMemory: level=" + level);
        // UI 不可见或系统内存偏低时，停止 1Hz 地图统计轮询，释放相关占用
        if (level >= ComponentCallbacks2.TRIM_MEMORY_UI_HIDDEN) {
            stopMapStatsUpdater();
            mUiHandler.removeCallbacksAndMessages(null);
        }
    }

    @Override
    protected void onDestroy() {
        Log.d(TAG, "onDestroy: 释放资源");

        if (mModelRenderer != null) {
            mModelRenderer.destroy();
            mModelRenderer = null;
        }

        super.onDestroy();
        if (mCameraPreviewView != null) {
            mCameraPreviewView.disableView();
        }

        mUiHandler.removeCallbacksAndMessages(null);

        if (mMenthaAR != null) {
            // 先摘回调再解绑，断开通知不会在 Activity 销毁后弹出
            mMenthaAR.setListener(null);
            mMenthaAR.stop();
        }
    }

    @Override
    public void onCameraStarted(int width, int height) {
        Log.d(TAG, "onCameraStarted: 摄像头视图启动，宽度=" + width + " 高度=" + height);
        mLastFrameWidth = width;
        mLastFrameHeight = height;
        if (width >= height) {
            // 横向帧重置提示标记，后续竖向帧可重新提示
            mOrientationHintShown = false;
        } else if (!mOrientationHintShown) {
            mUiHandler.postDelayed(mCheckPortraitFrameRunnable, 1500);
        }
    }

    private int mLastFrameWidth = 0;
    private int mLastFrameHeight = 0;
    private boolean mOrientationHintShown = false;
    private final Runnable mCheckPortraitFrameRunnable = () -> {
        if (!mOrientationHintShown && mLastFrameWidth > 0 && mLastFrameWidth < mLastFrameHeight) {
            mOrientationHintShown = true;
            Log.i(TAG, "相机帧为竖向缓冲(" + mLastFrameWidth + "x" + mLastFrameHeight
                    + ")，疑似被锁横屏，提示用户改用竖屏");
            showToast(getString(R.string.hint_landscape_lock_tilt));
        }
    };

    @Override
    public void onCameraStopped() {
        Log.d(TAG, "onCameraStopped: 摄像头视图停止");
    }

    @Override
    public void onCameraUnavailable(int cameraCount) {
        Log.w(TAG, "onCameraUnavailable: 相机不可用，检测到相机数量=" + cameraCount);
        runOnUiThread(() -> {
            showToast(getString(R.string.hint_no_camera));
            if (mFpsTextView != null) {
                mFpsTextView.setText(getString(R.string.hint_no_camera));
            }
        });
    }

    @Override
    public void onCameraFrame() {
        mFpsCalculator.measure();
        if (mFpsCalculator.isUpdated()) {
            final String fpsText = mFpsCalculator.getText();
            runOnUiThread(() -> mFpsTextView.setText(fpsText));
        }
    }

    private void showToast(final String str) {
        runOnUiThread(() -> Toast.makeText(MainActivity.this, str, Toast.LENGTH_LONG).show());
    }

    private void startMapStatsUpdater() {
        mUiHandler.removeCallbacks(mMapStatsUpdater);
        mUiHandler.postDelayed(mMapStatsUpdater, 1000);
    }

    private void stopMapStatsUpdater() {
        mUiHandler.removeCallbacks(mMapStatsUpdater);
    }

    private void initJoystick() {
        mJoystickView = findViewById(R.id.joystick_view);
        if (mJoystickView != null) {
            mJoystickView.setOnJoystickListener((angleDeg, intensity) -> {
                if (mModelRenderer != null && intensity > 0.01f) {
                    float speed = 3.0f * intensity;
                    float yawDelta = (float) Math.cos(Math.toRadians(angleDeg)) * speed;
                    float pitchDelta = -(float) Math.sin(Math.toRadians(angleDeg)) * speed;

                    // 摇杆方向直接映射到模型自转：向右偏航、向上俯仰
                    mModelRenderer.addUserRotation(yawDelta, pitchDelta);
                }
            });
            Log.d(TAG, "虚拟摇杆初始化完成");
        }
    }

    // 镜像与传感器方向控制：同步开关状态、按钮文案与下发
    private void initMirrorControls() {
        mBtnMirrorVertical = findViewById(R.id.btn_mirror_vertical);
        mBtnMirrorHorizontal = findViewById(R.id.btn_mirror_horizontal);
        mBtnReverseSensor = findViewById(R.id.btn_reverse_sensor);

        boolean mirrorVertical = mCameraPreviewView != null && mCameraPreviewView.isMirrorVertical();
        boolean mirrorHorizontal = mCameraPreviewView != null && mCameraPreviewView.isMirrorHorizontal();
        updateToggleButton(mBtnMirrorVertical, R.string.btn_mirror_vertical, mirrorVertical);
        updateToggleButton(mBtnMirrorHorizontal, R.string.btn_mirror_horizontal, mirrorHorizontal);
        updateToggleButton(mBtnReverseSensor, R.string.btn_reverse_sensor, isSensorReverseEnabled());

        if (mBtnMirrorVertical != null) {
            mBtnMirrorVertical.setOnClickListener(v ->
                    setMirrorVertical(mCameraPreviewView == null || !mCameraPreviewView.isMirrorVertical()));
        }
        if (mBtnMirrorHorizontal != null) {
            mBtnMirrorHorizontal.setOnClickListener(v ->
                    setMirrorHorizontal(mCameraPreviewView == null || !mCameraPreviewView.isMirrorHorizontal()));
        }
        if (mBtnReverseSensor != null) {
            mBtnReverseSensor.setOnClickListener(v -> setSensorReverse(!isSensorReverseEnabled()));
        }
    }

    private void setMirrorVertical(boolean enabled) {
        if (mCameraPreviewView != null) {
            mCameraPreviewView.setMirrorVertical(enabled);
        }
        updateToggleButton(mBtnMirrorVertical, R.string.btn_mirror_vertical, enabled);
    }

    private void setMirrorHorizontal(boolean enabled) {
        if (mCameraPreviewView != null) {
            mCameraPreviewView.setMirrorHorizontal(enabled);
        }
        updateToggleButton(mBtnMirrorHorizontal, R.string.btn_mirror_horizontal, enabled);
    }

    // 设置传感器方向反向：下发给 SDK 融合层并持久化，用于纠正 3DOF 方向
    private void setSensorReverse(boolean enabled) {
        if (mMenthaAR != null) {
            mMenthaAR.setPoseAssistReversed(enabled);
        }
        getSharedPreferences(PREFS_3DOF, MODE_PRIVATE)
                .edit().putBoolean(PREF_SENSOR_REVERSE, enabled).apply();
        updateToggleButton(mBtnReverseSensor, R.string.btn_reverse_sensor, enabled);
    }

    private boolean isSensorReverseEnabled() {
        return getSharedPreferences(PREFS_3DOF, MODE_PRIVATE)
                .getBoolean(PREF_SENSOR_REVERSE, false);
    }

    // 开关按钮文案：开启时加对勾前缀，与点云按钮的激活反馈保持一致
    private void updateToggleButton(Button button, int labelRes, boolean enabled) {
        if (button == null) return;
        String label = getString(labelRes);
        button.setText(enabled ? "✓" + label : label);
        button.setActivated(enabled);
    }

    private void togglePointCloudDisplay() {
        if (mMenthaAR == null || mBtnTogglePointCloud == null) {
            Log.e(TAG, "无法切换点云显示：SDK 未就绪");
            return;
        }
        setPointCloudVisible(!isPointCloudVisibleEnabled());
    }

    // 点云显示开关：下发 SDK 并持久化，下次启动自动恢复
    private void setPointCloudVisible(boolean visible) {
        if (mMenthaAR != null) {
            mMenthaAR.setPointCloudVisible(visible);
        }
        getSharedPreferences(PREFS_3DOF, MODE_PRIVATE)
                .edit().putBoolean(PREF_POINT_CLOUD, visible).apply();
        updatePointCloudButton(visible);
        showToast(getString(visible ? R.string.hint_pointcloud_enabled : R.string.hint_pointcloud_disabled));
        Log.d(TAG, visible ? "点云显示已启用" : "点云显示已禁用");
    }

    private boolean isPointCloudVisibleEnabled() {
        return getSharedPreferences(PREFS_3DOF, MODE_PRIVATE)
                .getBoolean(PREF_POINT_CLOUD, true);
    }

    private void updatePointCloudButton(boolean visible) {
        if (mBtnTogglePointCloud != null) {
            mBtnTogglePointCloud.setText(getString(visible
                    ? R.string.btn_pointcloud_enabled : R.string.btn_pointcloud_disabled));
            mBtnTogglePointCloud.setActivated(visible);
        }
    }

    private void toggleCameraPreview() {
        if (mCameraPreviewView == null) {
            Log.e(TAG, "无法切换相机画面：预览视图未就绪");
            return;
        }
        setCameraPreviewEnabled(!mCameraPreviewView.isCameraPreviewEnabled());
    }

    // 相机画面开关：只影响预览绘制，SLAM 采集继续运行；状态由预览视图持久化
    private void setCameraPreviewEnabled(boolean enabled) {
        if (mCameraPreviewView != null) {
            mCameraPreviewView.setCameraPreviewEnabled(enabled);
        }
        updateCameraPreviewButton(enabled);
        showToast(getString(enabled
                ? R.string.hint_camera_preview_enabled : R.string.hint_camera_preview_disabled));
        Log.d(TAG, enabled ? "相机画面已开启" : "相机画面已关闭");
    }

    private void updateCameraPreviewButton(boolean enabled) {
        if (mBtnToggleCameraPreview != null) {
            mBtnToggleCameraPreview.setText(getString(enabled
                    ? R.string.btn_camera_preview_enabled : R.string.btn_camera_preview_disabled));
            mBtnToggleCameraPreview.setActivated(enabled);
        }
    }

    private void switchCamera() {
        if (mCameraPreviewView != null) mCameraPreviewView.switchCamera(this::onCameraSwitchResult);
    }

    private void onCameraSwitchResult(int status, CameraPreviewView.CameraInfo camera) {
        if (status == CameraPreviewView.SWITCH_SINGLE_CAMERA) {
            showToast(getString(R.string.hint_camera_switch_single));
        } else if (status == CameraPreviewView.SWITCH_FAILED) {
            showToast(getString(R.string.hint_camera_switch_failed));
        } else if (camera.lensFacing == CameraCharacteristics.LENS_FACING_BACK) {
            showToast(getString(R.string.hint_camera_switched_back));
        } else if (camera.lensFacing == CameraCharacteristics.LENS_FACING_FRONT) {
            showToast(getString(R.string.hint_camera_switched_front));
        } else {
            showToast(getString(R.string.hint_camera_switched_other, camera.id));
        }
    }

    private void showCameraSelectDialog() {
        if (mCameraPreviewView == null) return;
        List<CameraPreviewView.CameraInfo> cameraList = mCameraPreviewView.getAvailableCameraInfos();
        if (cameraList.isEmpty()) {
            showToast(getString(R.string.hint_no_camera));
            return;
        }
        if (cameraList.size() == 1) {
            showToast(getString(R.string.hint_camera_switch_single));
            return;
        }

        int currentIndex = mCameraPreviewView.getCurrentCameraIndex();
        String[] cameraNames = new String[cameraList.size()];
        for (int i = 0; i < cameraList.size(); i++) {
            CameraPreviewView.CameraInfo info = cameraList.get(i);
            String name;
            if (info.lensFacing == CameraCharacteristics.LENS_FACING_BACK) {
                name = getString(R.string.camera_facing_back, info.id);
            } else if (info.lensFacing == CameraCharacteristics.LENS_FACING_FRONT) {
                name = getString(R.string.camera_facing_front, info.id);
            } else {
                name = getString(R.string.camera_facing_other, info.id);
            }
            if (i == currentIndex) {
                name += " (" + getString(R.string.icon_in_use) + ")";
            }
            cameraNames[i] = name;
        }

        new AlertDialog.Builder(this)
                .setTitle(R.string.dialog_select_camera)
                .setSingleChoiceItems(cameraNames, currentIndex, (dialog, which) -> {
                    dialog.dismiss();
                    if (which != currentIndex) {
                        mCameraPreviewView.switchCameraTo(which, this::onCameraSwitchResult);
                    }
                })
                .setNegativeButton(R.string.button_cancel, null)
                .show();
    }

    // 姿态辅助控制：传感器与融合均由 SDK 进程持有，仅下发开关并同步 UI
    private void init3DofControls() {
        if (mBtn3DofCube == null) {
            mBtn3DofCube = findViewById(R.id.btn_3dof_cube);
            if (mBtn3DofCube != null) {
                mBtn3DofCube.setOnClickListener(v -> toggle3DofMode());
            }
        }
        if (mBtnReverseSensor == null) {
            mBtnReverseSensor = findViewById(R.id.btn_reverse_sensor);
        }
    }

    // SDK 连接就绪后同步：能力探测与开关状态
    private void applyPoseAssistConfig() {
        if (mMenthaAR == null) return;
        mPoseAssistAvailable = mMenthaAR.isPoseAssistAvailable();
        Log.d(TAG, "姿态辅助可用: " + mPoseAssistAvailable);

        if (!mPoseAssistAvailable) {
            mIs3DofMode = false;
            mMenthaAR.setPoseAssistEnabled(false);
            if (mBtn3DofCube != null) {
                mBtn3DofCube.setVisibility(View.GONE);
            }
            if (mBtnReverseSensor != null) {
                mBtnReverseSensor.setVisibility(View.GONE);
            }
            return;
        }

        if (mBtn3DofCube != null) {
            mBtn3DofCube.setVisibility(View.VISIBLE);
            mBtn3DofCube.setText(getString(mIs3DofMode
                    ? R.string.btn_3dof_on : R.string.btn_3dof_off));
            mBtn3DofCube.setActivated(mIs3DofMode);
        }
        if (mBtnReverseSensor != null) {
            mBtnReverseSensor.setVisibility(View.VISIBLE);
        }
        mMenthaAR.setPoseAssistEnabled(mIs3DofMode);
        mMenthaAR.setPoseAssistReversed(isSensorReverseEnabled());
        updateToggleButton(mBtnReverseSensor, R.string.btn_reverse_sensor, isSensorReverseEnabled());
    }

    private void toggle3DofMode() {
        if (mMenthaAR == null || !mPoseAssistAvailable) {
            showToast(getString(R.string.hint_3dof_unavailable));
            if (mBtn3DofCube != null) {
                mBtn3DofCube.setVisibility(View.GONE);
            }
            if (mBtnReverseSensor != null) {
                mBtnReverseSensor.setVisibility(View.GONE);
            }
            return;
        }

        final boolean enabled = !mIs3DofMode;
        mIs3DofMode = enabled;
        mMenthaAR.setPoseAssistEnabled(enabled);
        if (mBtn3DofCube != null) {
            mBtn3DofCube.setText(getString(enabled
                    ? R.string.btn_3dof_on : R.string.btn_3dof_off));
            mBtn3DofCube.setActivated(enabled);
        }
        Log.d(TAG, enabled ? "姿态辅助已开启" : "姿态辅助已关闭，恢复纯视觉 SLAM");
    }
}
