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
package com.orb.slam2s.util;

import android.content.Context;
import android.util.Log;

import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;

// 地图管理工具类：负责地图文件的本地元数据存储、查询与跨进程保存/加载交互
public class MapManager {
    private static final String TAG = "MapManager";
    private static final String MAP_DIR_NAME = "SLAM/maps";
    private static final String MAP_METADATA_EXT = ".json";
    private static final int MAP_MAGIC = 0x4D415031;
    private static final int MAP_VERSION = 1;
    private static final int MAP_HEADER_BYTES = 16;
    private static final int MAP_POINT_HEADER_BYTES = 20;
    private static final int MAP_DESCRIPTOR_LENGTH_OFFSET = 16;
    private static final int MAP_POINT_GEOMETRY_BYTES = 20;
    private static final int MAP_DESCRIPTOR_BYTES = 32;
    private static final int AR_INFO_MAGIC = 0x4152494E;
    private static final int AR_INFO_VERSION = 1;
    private static final int AR_OBJECT_FIELDS_BYTES = 17 * 4;
    // AR 物体用户状态(缩放、水平旋转、俯仰)的配套文件，紧随地图文件 *.bin 保存
    public static final String AR_OBJECT_STATE_EXT = ".arobj";

    private final File mMapDirectory;

    public MapManager(Context context) {
        File externalDir = context.getExternalFilesDir(null);
        File baseDir = externalDir != null ? externalDir : context.getFilesDir();
        this.mMapDirectory = new File(baseDir, MAP_DIR_NAME);

        if (!mMapDirectory.exists() && !mMapDirectory.mkdirs()) {
            Log.w(TAG, "无法创建地图目录: " + mMapDirectory.getAbsolutePath());
        }
    }

    // 写入 AR 物体用户状态：state = {缩放系数, 水平旋转角, 俯仰角}
    public static void writeArObjectState(String mapBinPath, float[] state) throws IOException {
        try (FileOutputStream out = new FileOutputStream(mapBinPath + AR_OBJECT_STATE_EXT)) {
            String value = "1 " + state[0] + " " + state[1] + " " + state[2];
            out.write(value.getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
    }

    public static void installSavedMap(File stagedMap, File targetMap, boolean hasObjectState) throws IOException {
        MapFileTransaction.install(stagedMap, targetMap, hasObjectState);
    }

    // 按原生加载器的 MAP1 布局逐点校验暂存地图。
    static void requireSavableMap(File file) throws IOException {
        try (DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
            ByteBuffer header = readMapHeader(in);
            int magic = header.getInt();
            int version = header.getInt();
            header.getInt(); // 关键帧数量
            int points = header.getInt();
            int minPointBytes = MAP_POINT_HEADER_BYTES + MAP_POINT_GEOMETRY_BYTES;
            if (magic != MAP_MAGIC || version != MAP_VERSION || points <= 0
                    || file.length() < MAP_HEADER_BYTES + (long) points * minPointBytes) {
                throw new IOException("Invalid or empty map: " + file);
            }

            ByteBuffer pointHeader = ByteBuffer.allocate(MAP_POINT_HEADER_BYTES).order(ByteOrder.LITTLE_ENDIAN);
            byte[] payload = new byte[MAP_DESCRIPTOR_BYTES + MAP_POINT_GEOMETRY_BYTES];
            for (int i = 0; i < points; i++) {
                in.readFully(pointHeader.array());
                int descriptorBytes = pointHeader.getInt(MAP_DESCRIPTOR_LENGTH_OFFSET);
                if (descriptorBytes != 0 && descriptorBytes != MAP_DESCRIPTOR_BYTES) {
                    throw new IOException("Invalid descriptor length at map point " + i + ": " + file);
                }
                in.readFully(payload, 0, descriptorBytes + MAP_POINT_GEOMETRY_BYTES);
            }
        }
    }

    private static ByteBuffer readMapHeader(File file) throws IOException {
        try (DataInputStream in = new DataInputStream(new FileInputStream(file))) {
            return readMapHeader(in);
        }
    }

    private static ByteBuffer readMapHeader(DataInputStream in) throws IOException {
        byte[] header = new byte[MAP_HEADER_BYTES];
        in.readFully(header);
        return ByteBuffer.wrap(header).order(ByteOrder.LITTLE_ENDIAN);
    }

    public static void recoverPendingSave(File mapFile) throws IOException {
        synchronized (MapFileTransaction.LOCK) {
            MapFileTransaction.recoverLocked(mapFile.getAbsoluteFile().getParentFile());
        }
    }

    public static void deleteTemporaryFile(File file) {
        MapFileTransaction.deleteTemporaryFile(file);
    }

    // 读取 AR 物体用户状态，文件不存在或损坏时返回 null
    public static float[] readArObjectState(String mapBinPath) {
        synchronized (MapFileTransaction.LOCK) {
            try {
                MapFileTransaction.recoverLocked(new File(mapBinPath).getAbsoluteFile().getParentFile());
                File f = new File(mapBinPath + AR_OBJECT_STATE_EXT);
                if (!f.exists()) return null;
                try (FileInputStream fis = new FileInputStream(f)) {
                    byte[] buf = new byte[(int) Math.min(f.length(), 256)];
                    int n = fis.read(buf);
                    String[] t = new String(buf, 0, Math.max(n, 0), StandardCharsets.UTF_8).trim().split("\\s+");
                    if (t.length < 4 || !"1".equals(t[0])) return null;
                    float[] out = {Float.parseFloat(t[1]), Float.parseFloat(t[2]), Float.parseFloat(t[3])};
                    for (float v : out) {
                        if (Float.isNaN(v) || Float.isInfinite(v)) return null;
                    }
                    return out;
                }
            } catch (Exception e) {
                Log.w(TAG, "读取 AR 物体状态失败: " + e.getMessage());
                return null;
            }
        }
    }

    public boolean deleteMap(String mapName) {
        if (mapName == null || !mapName.equals(new File(mapName).getName())) return false;
        synchronized (MapFileTransaction.LOCK) {
            try {
                MapFileTransaction.recoverLocked(mMapDirectory);
                File mapFile = getMapFile(mapName);
                File arInfoFile = new File(mapFile.getPath() + ".arinfo");
                File metaFile = new File(mMapDirectory, mapName + MAP_METADATA_EXT);
                File arObjFile = new File(mapFile.getPath() + AR_OBJECT_STATE_EXT);
                if (mapFile.exists() && !mapFile.delete()) return false;
                boolean success = !arInfoFile.exists() || arInfoFile.delete();
                success &= !metaFile.exists() || metaFile.delete();
                success &= !arObjFile.exists() || arObjFile.delete();
                if (success) Log.d(TAG, "地图已删除: " + mapName);
                return success;
            } catch (Exception e) {
                Log.e(TAG, "删除地图失败: " + e.getMessage(), e);
                return false;
            }
        }
    }

    public ArrayList<MapInfo> getAllMaps() {
        ArrayList<MapInfo> maps = new ArrayList<>();

        synchronized (MapFileTransaction.LOCK) {
            try {
                MapFileTransaction.recoverLocked(mMapDirectory);
            } catch (IOException e) {
                Log.e(TAG, "恢复地图事务失败", e);
                return maps;
            }

            File[] files = mMapDirectory.listFiles();
            if (files == null) return maps;
            for (File file : files) {
                if (!file.isFile() || !file.getName().endsWith(".bin")) continue;
                MapInfo info = readBinHeader(file);
                MapInfo cached = loadMetadata(info.name);
                if (cached != null) info.createTime = cached.createTime;
                if (cached == null || !info.name.equals(cached.name) || info.keyFrames != cached.keyFrames
                        || info.mapPoints != cached.mapPoints || info.hasPlane != cached.hasPlane
                        || info.fileSize != cached.fileSize) {
                    saveMetadata(info);
                }
                maps.add(info);
            }
        }

        Collections.sort(maps, (m1, m2) -> Long.compare(m2.createTime, m1.createTime));

        return maps;
    }

    public File getMapDirectory() {
        return mMapDirectory;
    }

    public File getMapFile(String mapName) {
        return new File(mMapDirectory, mapName + ".bin");
    }

    public void saveMetadata(MapInfo info) {
        if (info == null) return;
        try {
            File metaFile = new File(mMapDirectory, info.name + MAP_METADATA_EXT);
            JSONObject json = new JSONObject();
            json.put("name", info.name);
            json.put("keyFrames", info.keyFrames);
            json.put("mapPoints", info.mapPoints);
            json.put("createTime", info.createTime);
            json.put("hasPlane", info.hasPlane);
            json.put("fileSize", info.fileSize);

            try (FileWriter writer = new FileWriter(metaFile)) {
                writer.write(json.toString(2));
            }
        } catch (Exception e) {
            Log.e(TAG, "保存元数据失败: " + e.getMessage(), e);
        }
    }

    // 从 .bin 二进制文件头读取关键帧与地图点数量
    private MapInfo readBinHeader(File file) {
        MapInfo info = new MapInfo();
        String fileName = file.getName();
        info.name = fileName.substring(0, fileName.length() - ".bin".length());
        info.filePath = file.getAbsolutePath();
        info.fileSize = file.length();
        info.createTime = file.lastModified();
        info.keyFrames = 0;
        info.mapPoints = 0;
        info.hasPlane = false;

        // .bin 头部格式: magic(4B) + version(4B) + nKFs(4B) + nMPs(4B)
        if (file.length() >= MAP_HEADER_BYTES) {
            try {
                ByteBuffer buf = readMapHeader(file);
                int magic = buf.getInt();
                buf.getInt(); // 版本号
                int nKFs = buf.getInt();
                int nMPs = buf.getInt();
                if (magic == MAP_MAGIC || magic == 0x534D4150 || nKFs > 0 || nMPs > 0) {
                    info.keyFrames = Math.max(0, nKFs);
                    info.mapPoints = Math.max(0, nMPs);
                }
            } catch (IOException e) {
                Log.w(TAG, "解析 .bin 头失败: " + e.getMessage());
            }
        }

        info.hasPlane = hasSavedPlane(new File(file.getPath() + ".arinfo"));
        return info;
    }

    // 校验平面数据和对象记录边界，与原生加载器使用同一文件布局。
    private static boolean hasSavedPlane(File file) {
        if (!file.isFile()) return false;
        try (RandomAccessFile in = new RandomAccessFile(file, "r")) {
            if (Integer.reverseBytes(in.readInt()) != AR_INFO_MAGIC
                    || Integer.reverseBytes(in.readInt()) != AR_INFO_VERSION || in.readUnsignedByte() != 1) {
                return false;
            }
            // 原点、法向量和范围共七个浮点数。
            for (int i = 0; i < 7; i++) {
                float value = Float.intBitsToFloat(Integer.reverseBytes(in.readInt()));
                if (Float.isNaN(value) || Float.isInfinite(value)) return false;
            }
            long objectCount = Integer.reverseBytes(in.readInt()) & 0xffffffffL;
            long length = in.length();
            int minObjectBytes = AR_OBJECT_FIELDS_BYTES + 4;
            if (objectCount > (length - in.getFilePointer()) / minObjectBytes) return false;
            for (long i = 0; i < objectCount; i++) {
                in.seek(in.getFilePointer() + AR_OBJECT_FIELDS_BYTES);
                long idBytes = Integer.reverseBytes(in.readInt()) & 0xffffffffL;
                long idStart = in.getFilePointer();
                if (idBytes > length - idStart) return false;
                in.seek(idStart + idBytes);
            }
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    private MapInfo loadMetadata(String mapName) {
        File metaFile = new File(mMapDirectory, mapName + MAP_METADATA_EXT);
        if (!metaFile.exists()) {
            return null;
        }

        try (FileInputStream fis = new FileInputStream(metaFile)) {
            byte[] data = new byte[(int) metaFile.length()];
            int read = fis.read(data);
            if (read <= 0) return null;

            JSONObject json = new JSONObject(new String(data, StandardCharsets.UTF_8));
            MapInfo info = new MapInfo();
            info.name = json.getString("name");
            info.keyFrames = json.getInt("keyFrames");
            info.mapPoints = json.getInt("mapPoints");
            info.createTime = json.getLong("createTime");
            info.hasPlane = json.getBoolean("hasPlane");
            info.fileSize = json.getLong("fileSize");

            return info;
        } catch (Exception e) {
            Log.e(TAG, "加载元数据失败: " + e.getMessage(), e);
            return null;
        }
    }

    public static class MapInfo {
        public String name;
        public int keyFrames;
        public int mapPoints;
        public long fileSize;
        public long createTime;
        public boolean hasPlane;
        public String filePath;
    }
}