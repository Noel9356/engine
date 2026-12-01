// AssetLoader implementation: see asset_loader.hpp for the contract.

#include "asset_loader.hpp"

#include <engine/file_asset_store/capabilities.hpp>
#include <engine/kernel/sha256.hpp>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <ios>
#include <limits>
#include <new>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#if defined(__linux__)
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#endif

namespace engine::file_asset_store
{

namespace
{

#if defined(__linux__)
// Issue posix_fadvise for the given fd; silently ignores failures (the
// hint is advisory and does not affect correctness).
void adviseFd(int fd, int advice) noexcept
{
    if (fd >= 0)
        ::posix_fadvise(fd, 0, 0, advice);
}

// Opens `pathname` while refusing to traverse a symbolic link in ANY path
// component: every intermediate component is opened as a directory with
// O_NOFOLLOW|O_DIRECTORY and the final component with O_NOFOLLOW|O_RDONLY.
// The path handed in is already canonicalized and containment-checked
// lexically; the walk closes the window where a directory inside the root
// is swapped for a symlink between canonicalization and the read - the swap
// is rejected with ELOOP instead of redirecting the read outside the root.
// Relative paths walk from the working directory. Component names longer
// than the filesystem NAME_MAX cannot exist and are refused, which keeps
// the fixed-size name buffer safe.
int openWithinNoSymlinks(const char *pathname) noexcept
{
    if (pathname == nullptr || *pathname == '\0')
    {
        errno = EINVAL;
        return -1;
    }
    const bool absolute = pathname[0] == '/';
    int directory = absolute ? ::open("/", O_RDONLY | O_DIRECTORY | O_CLOEXEC) : AT_FDCWD;
    if (absolute && directory < 0)
        return -1;
    const char *cursor = absolute ? pathname + 1 : pathname;
    int fileDescriptor = -1;
    for (;;)
    {
        const char *component = cursor;
        while (*cursor != '\0' && *cursor != '/')
            ++cursor;
        const bool trailingSlash = *cursor == '/';
        const std::size_t length = static_cast<std::size_t>(cursor - component);
        if (length == 0)
        {
            // Skip empty components (leading, doubled, trailing slashes);
            // end of path with no further component stops the walk.
            if (!trailingSlash)
                break;
            ++cursor;
            continue;
        }
        if (length >= 256)
        {
            errno = ENAMETOOLONG;
            break;
        }
        char name[256];
        std::memcpy(name, component, length);
        name[length] = '\0';
        if (trailingSlash)
        {
            const int next = ::openat(directory, name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
            if (next < 0)
                break;
            if (directory != AT_FDCWD)
                ::close(directory);
            directory = next;
            ++cursor;
            continue;
        }
        // Final component: the file itself. O_NOFOLLOW rejects a symlink
        // swapped in for the leaf between canonicalization and the open.
        fileDescriptor = ::openat(directory, name, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        break;
    }
    if (directory != AT_FDCWD)
        ::close(directory);
    return fileDescriptor;
}

// Permission failures are read failures, not missing files: a file that
// exists but cannot be opened by this process is a different condition
// from a path no longer on disk, and the error taxonomy keeps them apart.
bool isPermissionFailure() noexcept
{
    return errno == EACCES || errno == EPERM;
}
#endif

} // namespace

std::pair<std::uint64_t, AssetError> AssetLoader::stat(const std::filesystem::path &path) const noexcept
{
    const std::uint64_t maxFileBytes
        = config_ != nullptr ? config_->maximumFileBytes : defaultMaximumFileBytes;
    std::error_code      filesystemError;
    const std::uintmax_t fileSize = std::filesystem::file_size(path, filesystemError);
    if (filesystemError)
    {
        // A permission failure describes a file that exists but cannot be
        // reached; anything else is treated as a missing path.
        const bool denied = filesystemError.value() == static_cast<int>(std::errc::permission_denied)
            || filesystemError.value() == EPERM;
        return {0, denied ? AssetError::ReadFailed : AssetError::FileNotFound};
    }
    if (fileSize > maxFileBytes
        || fileSize > static_cast<std::uintmax_t>(std::numeric_limits<std::size_t>::max())
        || fileSize > static_cast<std::uintmax_t>(std::numeric_limits<std::streamsize>::max()))
        return {0, AssetError::FileTooLarge};
    return {static_cast<std::uint64_t>(fileSize), AssetError::None};
}

std::vector<std::uint8_t> AssetLoader::read(
    const std::filesystem::path &path, std::uint64_t expectedSize, AssetError *error) const
{
#if defined(__linux__)
    const bool readaheadHint = config_ != nullptr && config_->readaheadHint;
    const bool dropAfterRead = config_ != nullptr && config_->dropAfterRead;
#endif

    std::vector<std::uint8_t> loaded;
    try
    {
        loaded.resize(static_cast<std::size_t>(expectedSize));
    }
    catch (const std::bad_alloc &)
    {
        if (error != nullptr)
            *error = AssetError::CapacityExceeded;
        return {};
    }

#if defined(__linux__)
    // Read from an opened descriptor instead of mapping the file. The open
    // walks the path component by component refusing symlinks everywhere
    // (see openWithinNoSymlinks), and the final component's own O_NOFOLLOW
    // guards against the leaf being replaced between canonicalization and
    // open. This handles empty files and reports concurrent truncation as an
    // ordinary read failure rather than risking a fault while touching
    // mapped pages.
    {
        const int fd = openWithinNoSymlinks(path.c_str());
        if (fd < 0)
        {
            if (error != nullptr)
                *error = isPermissionFailure() ? AssetError::ReadFailed : AssetError::FileNotFound;
            return {};
        }
        if (readaheadHint)
            adviseFd(fd, POSIX_FADV_WILLNEED);

        struct stat fileStatus{};
        if (::fstat(fd, &fileStatus) != 0 || fileStatus.st_size < 0
            || static_cast<std::uintmax_t>(fileStatus.st_size) != expectedSize)
        {
            ::close(fd);
            if (error != nullptr)
                *error = AssetError::ReadFailed;
            return {};
        }

        std::size_t offset     = 0;
        bool        readFailed = false;
        while (offset < loaded.size())
        {
            const std::size_t remaining = loaded.size() - offset;
            const std::size_t chunkSize = std::min<std::size_t>(
                remaining, static_cast<std::size_t>(std::numeric_limits<ssize_t>::max()));
            const ssize_t count = ::read(fd, loaded.data() + offset, chunkSize);
            if (count < 0 && errno == EINTR)
                continue;
            if (count <= 0)
            {
                readFailed = true;
                break;
            }
            offset += static_cast<std::size_t>(count);
        }
        if (!readFailed)
        {
            // Verify the file did not grow past the expected size between
            // fstat and the final read.
            std::uint8_t extraByte = 0;
            ssize_t     count      = 0;
            do
            {
                count = ::read(fd, &extraByte, 1u);
            } while (count < 0 && errno == EINTR);
            readFailed = count != 0;
        }
        if (dropAfterRead)
            adviseFd(fd, POSIX_FADV_DONTNEED);
        ::close(fd);
        if (readFailed)
        {
            if (error != nullptr)
                *error = AssetError::ReadFailed;
            return {};
        }
    }
#else
    std::ifstream stream(path, std::ios::binary);
    if (!stream)
    {
        if (error != nullptr)
            *error = AssetError::FileNotFound;
        return {};
    }
    if (!loaded.empty())
    {
        stream.read(reinterpret_cast<char *>(loaded.data()), static_cast<std::streamsize>(loaded.size()));
        if (stream.gcount() != static_cast<std::streamsize>(loaded.size()))
        {
            if (error != nullptr)
                *error = AssetError::ReadFailed;
            return {};
        }
    }
    if (stream.peek() != std::char_traits<char>::eof())
    {
        if (error != nullptr)
            *error = AssetError::ReadFailed;
        return {};
    }
#endif
    if (error != nullptr)
        *error = AssetError::None;
    return loaded;
}

bool AssetLoader::verifyHash(const std::vector<std::uint8_t> &bytes, const std::string &expectedSha256) const
{
    if (expectedSha256.empty())
        return true;
    const std::string digest = engine::Sha256::hexDigest(bytes.data(), bytes.size());
    return engine::sha256HexDigestsEqual(digest, expectedSha256);
}

} // namespace engine::file_asset_store
