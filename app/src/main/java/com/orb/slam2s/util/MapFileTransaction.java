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

import android.system.ErrnoException;
import android.system.Os;
import android.util.Log;

import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;

final class MapFileTransaction {
    static final Object LOCK = new Object();
    private static final String TAG = "MapManager";
    private static final String DIRECTORY = ".map-transaction";
    private static final String READY = "ready";
    private static final String NEXT_MAP = "new.bin";
    private static final String[] SIDECARS = {".arinfo", MapManager.AR_OBJECT_STATE_EXT};

    static void install(File staged, File target, boolean hasObjectState) throws IOException {
        synchronized (LOCK) {
            File parent = target.getAbsoluteFile().getParentFile();
            if (parent == null) throw new IOException("Map requires a parent directory: " + target);
            MapManager.requireSavableMap(staged);
            File transaction = new File(parent, DIRECTORY);
            recoverLocked(parent);
            if (!transaction.mkdir()) throw new IOException("Cannot create map transaction: " + transaction);

            int sidecarCount = hasObjectState ? SIDECARS.length : 1;
            try {
                int originalSidecars = stageFiles(staged, target, transaction, sidecarCount);
                File prepared = new File(transaction, "preparing");
                try (FileOutputStream file = new FileOutputStream(prepared);
                     DataOutputStream record = new DataOutputStream(file)) {
                    record.writeUTF(target.getName());
                    record.writeBoolean(hasObjectState);
                    record.writeInt(originalSidecars);
                    record.flush();
                    file.getFD().sync();
                }
                rename(prepared, new File(transaction, READY));

                for (int i = 0; i < sidecarCount; i++) {
                    String suffix = SIDECARS[i];
                    File destination = sidecar(target, suffix);
                    if ((originalSidecars & (1 << i)) != 0) {
                        rename(destination, new File(transaction, "old" + suffix));
                    }
                    rename(new File(transaction, "new" + suffix), destination);
                }
                // 主文件移出事务目录即表示提交成功。
                rename(new File(transaction, NEXT_MAP), target);
            } catch (IOException failure) {
                try {
                    recoverLocked(parent);
                } catch (IOException recoveryFailure) {
                    failure.addSuppressed(recoveryFailure);
                }
                throw failure;
            }

            cleanup(transaction, new File(transaction, READY));
        }
    }

    private static int stageFiles(File staged, File target, File transaction, int sidecarCount) throws IOException {
        int originalSidecars = 0;
        for (int i = 0; i < sidecarCount; i++) {
            String suffix = SIDECARS[i];
            File destination = sidecar(target, suffix);
            if (destination.exists()) {
                if (!destination.isFile()) throw new IOException("Invalid map sidecar: " + destination);
                originalSidecars |= 1 << i;
            }
            rename(sidecar(staged, suffix), new File(transaction, "new" + suffix));
        }
        rename(staged, new File(transaction, NEXT_MAP));
        return originalSidecars;
    }

    // 主文件尚未提交时恢复旧配套文件，恢复过程可以重复执行。
    static void recoverLocked(File parent) throws IOException {
        if (parent == null) return;
        File transaction = new File(parent, DIRECTORY);
        if (!transaction.exists()) return;
        File ready = new File(transaction, READY);
        if (ready.exists() && new File(transaction, NEXT_MAP).exists()) {
            rollback(parent, transaction, ready);
        }
        cleanup(transaction, ready);
    }

    private static void cleanup(File transaction, File ready) {
        // 保留事务记录的文件齐备性，直到记录成功移除。
        if (!deleteTemporaryFile(ready)) return;
        deleteTemporaryFile(new File(transaction, NEXT_MAP));
        for (String suffix : SIDECARS) {
            deleteTemporaryFile(new File(transaction, "old" + suffix));
            deleteTemporaryFile(new File(transaction, "new" + suffix));
        }
        deleteTemporaryFile(new File(transaction, "preparing"));
        deleteTemporaryFile(new File(transaction, "finished"));
        deleteTemporaryFile(transaction);
    }

    private static void rollback(File parent, File transaction, File ready) throws IOException {
        try (DataInputStream record = new DataInputStream(new FileInputStream(ready))) {
            String name = record.readUTF();
            if (name.isEmpty() || name.equals(".") || name.equals("..") || !name.equals(new File(name).getName())) {
                throw new IOException("Invalid target in map transaction: " + name);
            }
            File target = new File(parent, name);
            int count = record.readBoolean() ? SIDECARS.length : 1;
            int originalSidecars = record.readInt();
            for (int i = count - 1; i >= 0; i--) {
                String suffix = SIDECARS[i];
                File destination = sidecar(target, suffix);
                File backup = new File(transaction, "old" + suffix);
                if (backup.exists()) {
                    rename(backup, destination);
                } else if ((originalSidecars & (1 << i)) == 0 && !new File(transaction, "new" + suffix).exists()
                        && !deleteTemporaryFile(destination)) {
                    throw new IOException("Cannot remove uncommitted map sidecar: " + destination);
                }
            }
        }
    }

    private static File sidecar(File map, String suffix) {
        return new File(map.getPath() + suffix);
    }

    private static void rename(File from, File to) throws IOException {
        try {
            Os.rename(from.getPath(), to.getPath());
        } catch (ErrnoException e) {
            throw new IOException("Cannot move map file from " + from + " to " + to, e);
        }
    }

    static boolean deleteTemporaryFile(File file) {
        if (!file.exists() || file.delete() || !file.exists()) return true;
        Log.w(TAG, "无法删除地图临时文件: " + file);
        return false;
    }
}