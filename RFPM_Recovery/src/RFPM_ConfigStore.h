#pragma once

#include "RFPM_CRC32.h"
#include <littlefs/lfs.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Prototype: the caller must inhibit outputs before any flash operation, serialize
// access, and keep outputs inhibited until a verified configuration is loaded
// after reboot. An interrupted directory exchange requires manual recovery.
template <size_t ImageSize>
class RFPM_ConfigStore {
    static_assert(ImageSize > 0 && ImageSize <= INT32_MAX - 16, "Invalid configuration size");

public:
    enum class Status { Ready, Missing, Interrupted, Invalid, StorageError };

    RFPM_ConfigStore(lfs_t &filesystem, uint8_t device)
        : fs_(filesystem), device_(device), receiving_(false), candidate_verified_(false),
          received_(0) {}
    RFPM_ConfigStore(const RFPM_ConfigStore &) = delete;
    RFPM_ConfigStore &operator=(const RFPM_ConfigStore &) = delete;

    template <typename Validate>
    Status load_active(uint8_t *image, Validate validate) {
        const int next = directory("/config-next");
        const int old = directory("/config-old");
        const int repair = directory("/config-repair");
        if (next < 0 || old < 0 || repair < 0) return Status::StorageError;
        if (next || old || repair) return Status::Interrupted;
        const int current = directory("/config");
        if (current < 0) return Status::StorageError;
        if (!current) return Status::Missing;
        return file_status(read_file(current_paths()[0], image, validate));
    }

    template <typename Validate>
    Status load_version(size_t version, uint8_t *image, Validate validate) {
        if (version >= 6) return Status::Invalid;
        const int next = directory("/config-next");
        const int old = directory("/config-old");
        const int repair = directory("/config-repair");
        if (next < 0 || old < 0 || repair < 0) return Status::StorageError;
        if (next || old || repair) return Status::Interrupted;
        const int current = directory("/config");
        if (current < 0) return Status::StorageError;
        if (!current) return Status::Missing;
        return file_status(read_file(current_paths()[version], image, validate));
    }

    bool begin_stage(uint32_t expected_crc) {
        if (receiving_) return false;
        candidate_verified_ = false;
        if (directory("/config-next") != 0 || directory("/config-old") != 0 ||
            directory("/config-repair") != 0) return false;
        uint8_t header[16] = {'R', 'F', 'P', 'C', 1, device_, 0, 0};
        put32(header + 8, static_cast<uint32_t>(ImageSize));
        put32(header + 12, expected_crc);
        lfs_file_t file;
        if (lfs_file_open(&fs_, &file, "/config-candidate",
                          LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) < 0) return false;
        const bool ok = lfs_file_write(&fs_, &file, header, sizeof header) ==
                        static_cast<lfs_ssize_t>(sizeof header) && lfs_file_sync(&fs_, &file) == 0;
        const int closed = lfs_file_close(&fs_, &file);
        if (!ok || closed < 0) return false;
        received_ = 0;
        receiving_ = true;
        return true;
    }

    // Chunks are ordered; identical, fully received chunks may be retried.
    bool stage_chunk(size_t offset, const uint8_t *data, size_t size) {
        if (!receiving_ || !data || !size || offset > ImageSize || size > ImageSize - offset ||
            offset > received_ || (offset < received_ && size > received_ - offset)) return false;
        lfs_file_t file;
        if (lfs_file_open(&fs_, &file, "/config-candidate", LFS_O_RDWR) < 0) {
            receiving_ = false;
            return false;
        }
        bool ok = lfs_file_seek(&fs_, &file, static_cast<lfs_soff_t>(16 + offset), LFS_SEEK_SET) ==
                  static_cast<lfs_soff_t>(16 + offset);
        if (ok && offset == received_) {
            ok = lfs_file_write(&fs_, &file, data, size) == static_cast<lfs_ssize_t>(size) &&
                 lfs_file_sync(&fs_, &file) == 0;
        } else if (ok) {
            uint8_t buffer[64];
            size_t checked = 0;
            while (checked < size && ok) {
                const size_t count = size - checked < sizeof buffer ? size - checked : sizeof buffer;
                ok = lfs_file_read(&fs_, &file, buffer, count) == static_cast<lfs_ssize_t>(count) &&
                     memcmp(buffer, data + checked, count) == 0;
                checked += count;
            }
        }
        const int closed = lfs_file_close(&fs_, &file);
        if (!ok || closed < 0) {
            receiving_ = false;
            return false;
        }
        if (offset == received_) received_ += size;
        return true;
    }

    template <typename Validate>
    bool finish_stage(Validate validate) {
        if (!receiving_ || received_ != ImageSize) return false;
        receiving_ = false;
        uint8_t verified[ImageSize];
        candidate_verified_ = read_file("/config-candidate", verified, validate) == FileResult::Valid;
        return candidate_verified_;
    }

    void abort_stage() {
        receiving_ = false;
        candidate_verified_ = false;
    }

    template <typename Validate>
    bool stage(const uint8_t *image, uint32_t expected_crc, Validate validate) {
        if (!image) {
            abort_stage();
            return false;
        }
        return begin_stage(expected_crc) && stage_chunk(0, image, ImageSize) &&
               finish_stage(validate);
    }

    // False after a filesystem error can mean that the exchange took effect.
    // Do not resume outputs or retry blindly; inspect the store after reboot.
    template <typename Validate>
    bool commit(Validate validate) {
        if (!candidate_verified_ || receiving_) return false;
        const int next = directory("/config-next");
        const int old = directory("/config-old");
        const int current = directory("/config");
        if (next != 0 || old != 0 || directory("/config-repair") != 0 || current < 0)
            return false;

        uint8_t image[ImageSize];
        if (read_file("/config-candidate", image, validate) != FileResult::Valid) return false;
        if (current && read_file(current_paths()[0], image, validate) != FileResult::Valid)
            return false;
        candidate_verified_ = false;
        if (lfs_mkdir(&fs_, "/config-next") < 0) return false;
        if (!copy_file("/config-candidate", next_paths()[0], validate)) return false;
        if (current) {
            bool missing = false;
            for (size_t i = 0; i < 5; ++i) {
                lfs_info info;
                const int result = lfs_stat(&fs_, current_paths()[i], &info);
                if (result == LFS_ERR_NOENT) {
                    if (i == 0) return false;
                    missing = true;
                    continue;
                }
                if (result < 0 || info.type != LFS_TYPE_REG || missing ||
                    !copy_file(current_paths()[i], next_paths()[i + 1], validate)) return false;
            }
            if (lfs_rename(&fs_, "/config", "/config-old") < 0) return false;
        }
        if (lfs_rename(&fs_, "/config-next", "/config") < 0) return false;
        if (current && !remove_directory("/config-old", old_paths())) return false;
        return true;
    }

    // Explicitly recover a corrupt active file from a verified numbered backup.
    // No automatic fallback is performed, and the five backup files are unchanged.
    template <typename Validate>
    bool recover_invalid_active(size_t version, Validate validate) {
        if (receiving_ || version == 0 || version >= 6) return false;
        uint8_t image[ImageSize];
        if (load_active(image, validate) != Status::Invalid ||
            load_version(version, image, validate) != Status::Ready) return false;
        candidate_verified_ = false;
        if (lfs_mkdir(&fs_, "/config-repair") < 0) return false;
        if (!copy_file(current_paths()[version], "/config-repair/0", validate)) return false;
        if (lfs_rename(&fs_, "/config-repair/0", "/config/0") < 0) return false;
        return lfs_remove(&fs_, "/config-repair") == 0;
    }

    // Operator-selected recovery; callers must retain inhibition even on failure.
    template <typename Validate>
    bool resolve_interrupted(bool keep_new, Validate validate) {
        const int next = directory("/config-next");
        const int old = directory("/config-old");
        const int current = directory("/config");
        const int repair = directory("/config-repair");
        if (next < 0 || old < 0 || current < 0 || repair < 0 ||
            (repair && (next || old || !current))) return false;
        if (repair) {
            uint8_t image[ImageSize];
            if (keep_new) {
                lfs_info info;
                const int candidate = lfs_stat(&fs_, "/config-repair/0", &info);
                if (candidate == LFS_ERR_NOENT) {
                    if (read_file(current_paths()[0], image, validate) != FileResult::Valid)
                        return false;
                } else {
                    if (candidate < 0 || info.type != LFS_TYPE_REG ||
                        read_file("/config-repair/0", image, validate) != FileResult::Valid ||
                        lfs_rename(&fs_, "/config-repair/0", "/config/0") < 0) return false;
                }
            } else {
                const int removed = lfs_remove(&fs_, "/config-repair/0");
                if (removed < 0 && removed != LFS_ERR_NOENT) return false;
            }
            return lfs_remove(&fs_, "/config-repair") == 0;
        }
        if ((!next && !old) ||
            (next && old && current)) return false;
        uint8_t image[ImageSize];
        if (next && current && !old) {
            if (keep_new || read_file(current_paths()[0], image, validate) != FileResult::Valid)
                return false;
            return remove_directory("/config-next", next_paths());
        }
        if (next && !current && old) {
            const char *selected = keep_new ? next_paths()[0] : old_paths()[0];
            if (read_file(selected, image, validate) != FileResult::Valid) return false;
            if (keep_new) {
                if (lfs_rename(&fs_, "/config-next", "/config") < 0) return false;
                return remove_directory("/config-old", old_paths());
            }
            if (lfs_rename(&fs_, "/config-old", "/config") < 0) return false;
            return remove_directory("/config-next", next_paths());
        }
        if (!next && current && old) {
            const char *selected = keep_new ? current_paths()[0] : old_paths()[0];
            if (read_file(selected, image, validate) != FileResult::Valid) return false;
            if (keep_new) return remove_directory("/config-old", old_paths());
            if (lfs_rename(&fs_, "/config", "/config-next") < 0 ||
                lfs_rename(&fs_, "/config-old", "/config") < 0) return false;
            return remove_directory("/config-next", next_paths());
        }
        if (next && !current && !old && keep_new &&
            read_file(next_paths()[0], image, validate) == FileResult::Valid)
            return lfs_rename(&fs_, "/config-next", "/config") == 0;
        return false;
    }

private:
    enum class FileResult { Valid, Invalid, StorageError };

    static Status file_status(FileResult result) {
        if (result == FileResult::Valid) return Status::Ready;
        return result == FileResult::Invalid ? Status::Invalid : Status::StorageError;
    }
    static const char *const *current_paths() {
        static const char *const paths[] = {"/config/0", "/config/1", "/config/2",
                                           "/config/3", "/config/4", "/config/5"};
        return paths;
    }
    static const char *const *next_paths() {
        static const char *const paths[] = {"/config-next/0", "/config-next/1", "/config-next/2",
                                           "/config-next/3", "/config-next/4", "/config-next/5"};
        return paths;
    }
    static const char *const *old_paths() {
        static const char *const paths[] = {"/config-old/0", "/config-old/1", "/config-old/2",
                                           "/config-old/3", "/config-old/4", "/config-old/5"};
        return paths;
    }

    int directory(const char *path) {
        lfs_info info;
        const int result = lfs_stat(&fs_, path, &info);
        if (result == LFS_ERR_NOENT) return 0;
        if (result < 0 || info.type != LFS_TYPE_DIR) return -1;
        return 1;
    }

    static void put32(uint8_t *p, uint32_t value) {
        for (size_t i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(value >> (i * 8));
    }
    static uint32_t get32(const uint8_t *p) {
        uint32_t value = 0;
        for (size_t i = 0; i < 4; ++i) value |= static_cast<uint32_t>(p[i]) << (i * 8);
        return value;
    }

    bool write_file(const char *path, const uint8_t *image, bool exclusive) {
        uint8_t header[16] = {'R', 'F', 'P', 'C', 1, device_, 0, 0};
        put32(header + 8, static_cast<uint32_t>(ImageSize));
        put32(header + 12, RFPM_CRC32::compute(image, ImageSize));
        lfs_file_t file;
        const int flags = LFS_O_WRONLY | LFS_O_CREAT | (exclusive ? LFS_O_EXCL : LFS_O_TRUNC);
        if (lfs_file_open(&fs_, &file, path, flags) < 0) return false;
        const bool ok = lfs_file_write(&fs_, &file, header, sizeof header) ==
                            static_cast<lfs_ssize_t>(sizeof header) &&
                        lfs_file_write(&fs_, &file, image, ImageSize) ==
                            static_cast<lfs_ssize_t>(ImageSize) &&
                        lfs_file_sync(&fs_, &file) == 0;
        const int closed = lfs_file_close(&fs_, &file);
        return ok && closed == 0;
    }

    template <typename Validate>
    FileResult read_file(const char *path, uint8_t *image, Validate validate) {
        if (!image) return FileResult::Invalid;
        lfs_file_t file;
        const int opened = lfs_file_open(&fs_, &file, path, LFS_O_RDONLY);
        if (opened < 0) return opened == LFS_ERR_NOENT ? FileResult::Invalid : FileResult::StorageError;
        uint8_t header[16];
        const lfs_soff_t size = lfs_file_size(&fs_, &file);
        lfs_ssize_t header_read = 0, image_read = 0;
        if (size == static_cast<lfs_soff_t>(sizeof header + ImageSize)) {
            header_read = lfs_file_read(&fs_, &file, header, sizeof header);
            if (header_read == static_cast<lfs_ssize_t>(sizeof header))
                image_read = lfs_file_read(&fs_, &file, image, ImageSize);
        }
        const int closed = lfs_file_close(&fs_, &file);
        if (size < 0 || header_read < 0 || image_read < 0 || closed < 0)
            return FileResult::StorageError;
        if (size != static_cast<lfs_soff_t>(sizeof header + ImageSize) ||
            header_read != static_cast<lfs_ssize_t>(sizeof header) ||
            image_read != static_cast<lfs_ssize_t>(ImageSize) ||
            memcmp(header, "RFPC", 4) != 0 || header[4] != 1 || header[5] != device_ ||
            header[6] != 0 || header[7] != 0 || get32(header + 8) != ImageSize ||
            get32(header + 12) != RFPM_CRC32::compute(image, ImageSize) ||
            !validate(image, ImageSize)) return FileResult::Invalid;
        return FileResult::Valid;
    }

    template <typename Validate>
    bool copy_file(const char *from, const char *to, Validate validate) {
        uint8_t image[ImageSize];
        uint8_t verified[ImageSize];
        return read_file(from, image, validate) == FileResult::Valid && write_file(to, image, true) &&
               read_file(to, verified, validate) == FileResult::Valid &&
               memcmp(image, verified, ImageSize) == 0;
    }

    bool remove_directory(const char *path, const char *const *paths) {
        for (size_t i = 6; i > 0; --i) {
            const int result = lfs_remove(&fs_, paths[i - 1]);
            if (result < 0 && result != LFS_ERR_NOENT) return false;
        }
        return lfs_remove(&fs_, path) == 0;
    }

    lfs_t &fs_;
    uint8_t device_;
    bool receiving_;
    bool candidate_verified_;
    size_t received_;
};
