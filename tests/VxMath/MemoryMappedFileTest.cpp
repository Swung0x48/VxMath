//
// Test suite for VxMemoryMappedFile
//
// This test file requires the Google Test framework and a temporary
// directory for filesystem operations. It covers:
// 1. Successful mapping of valid files (including empty ones).
// 2. Data integrity verification after mapping.
// 3. Correct handling of file size reporting.
// 4. Graceful failure when mapping non-existent files or directories.
// 5. Proper resource (file handle) release upon destruction.
//

#include "XText.h"
#include "XPathText.h"
#include "VxMath.h"
#include "TemporaryDirectory.h"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>


// Use std::filesystem for test I/O; it is more reliable across platforms.

// Helper function to create a file with specific content
void CreateFileWithContent(const XText& path, const XText& content) {
    std::ofstream file(path.CStr(), std::ios::out | std::ios::binary | std::ios::trunc);
    if (!file) {
        throw std::runtime_error((XText("Failed to open file for writing: ") + path).CStr());
    }
    file.write(content.CStr(), content.Size());
    file.flush();
    file.close();
}

// Helper function to remove a file
void RemoveFile(const XText& path) {
    std::remove(path.CStr());
}

// A test fixture for managing a temporary directory for file I/O tests
class VxMemoryMappedFileTest : public ::testing::Test {
protected:
    // This function is called before each test is run
    void SetUp() override {
        ASSERT_TRUE(m_directory.IsValid());
        temp_dir = m_directory.Path();
    }

    // This function is called after each test is run
    void TearDown() override {
        std::error_code ec;
        if (!temp_dir.IsEmpty())
            std::filesystem::remove_all(temp_dir.CStr(), ec);
    }

    // Helper to get the full path for a file in our temp directory
    XText GetFullPath(const XText& filename) const {
        return XPathText((std::filesystem::path(temp_dir.CStr()) / filename.CStr()));
    }

protected:
    TemporaryDirectory m_directory;
    XText temp_dir;
};

// Test Case 1: Successful mapping of a valid, non-empty file
TEST_F(VxMemoryMappedFileTest, MapsValidFileSuccessfully) {
    const XText filename = GetFullPath("test.txt");
    const XText content = "Hello Mapped World!";
    CreateFileWithContent(filename, content);

    {
        std::error_code ec;
        const auto size = std::filesystem::file_size(filename.CStr(), ec);
        ASSERT_FALSE(ec) << "Failed to stat test file for sanity check: " << filename << " (" << XErrorText(ec) << ")";
        ASSERT_EQ(static_cast<size_t>(size), content.Size()) << "Sanity check: file size mismatch before mapping.";
    }

    // Construct the object with the path to the valid file
    VxMemoryMappedFile mmf(const_cast<char*>(filename.CStr()));

    // 1. Verify the mapping was successful
    ASSERT_TRUE(mmf.IsValid()) << "MMF should be valid for an existing file. ErrorType=" << (int)mmf.GetErrorType() << " FileSize=" << mmf.GetFileSize();
    ASSERT_EQ(mmf.GetErrorType(), VxMMF_NoError) << "Error type should be NoError for a successful mapping.";

    // 2. Verify the file size is reported correctly
    ASSERT_EQ(mmf.GetFileSize(), content.Size()) << "Reported file size should match actual content length.";

    // 3. Verify the memory content is correct
    void* base_ptr = mmf.GetBase();
    ASSERT_NE(base_ptr, nullptr) << "Base pointer should not be null for a valid mapping.";

    // Compare the memory content with the original string
    EXPECT_EQ(0, memcmp(base_ptr, content.CStr(), content.Size())) << "Memory content does not match file content.";
}

// Test Case 2: Handling of zero-byte (empty) files
TEST_F(VxMemoryMappedFileTest, HandlesEmptyFileGracefully) {
    const XText filename = GetFullPath("empty.txt");
    CreateFileWithContent(filename, ""); // Create a 0-byte file

    VxMemoryMappedFile mmf(const_cast<char*>(filename.CStr()));

    // 1. Verify the mapping is considered valid
    ASSERT_FALSE(mmf.IsValid()) << "MMF should not be valid for an empty file.";
    ASSERT_EQ(mmf.GetErrorType(), VxMMF_FileMapping) << "Error type should be FileMapping for an empty file.";

    // 2. Verify the file size is 0
    ASSERT_EQ(mmf.GetFileSize(), 0) << "File size for an empty file should be 0.";

    // 3. Verify GetBase() returns nullptr
    ASSERT_EQ(mmf.GetBase(), nullptr) << "Base pointer for an empty file should be null.";
}

// Test Case 3: Error handling for non-existent files
TEST_F(VxMemoryMappedFileTest, FailsGracefullyForNonExistentFile) {
    const XText filename = GetFullPath("non_existent_file.txt");

    // Attempt to map a file that does not exist
    VxMemoryMappedFile mmf(const_cast<char*>(filename.CStr()));

    // 1. Verify the mapping is marked as invalid
    ASSERT_FALSE(mmf.IsValid()) << "MMF should be invalid for a non-existent file.";

    // 2. Verify the correct error type is reported
    ASSERT_EQ(mmf.GetErrorType(), VxMMF_FileOpen) << "Error type should be FileOpen.";

    // 3. Verify size and base pointer reflect the failure
    ASSERT_EQ(mmf.GetFileSize(), 0) << "File size should be 0 on failure.";
    ASSERT_EQ(mmf.GetBase(), nullptr) << "Base pointer should be null on failure.";
}

// Test Case 4: Error handling when trying to map a directory
TEST_F(VxMemoryMappedFileTest, FailsGracefullyForDirectoryPath) {
    // Use the path to the temporary directory itself
    const XText& directory_path = temp_dir;

    VxMemoryMappedFile mmf(const_cast<char*>(directory_path.CStr()));

    // 1. Verify the mapping is invalid
    ASSERT_FALSE(mmf.IsValid()) << "MMF should be invalid when given a directory path.";

    // 2. Verify the error type indicates a file opening problem
    ASSERT_EQ(mmf.GetErrorType(), VxMMF_FileOpen) << "Error type should be FileOpen for a directory.";

    // 3. Verify size and base pointer are in a failed state
    ASSERT_EQ(mmf.GetFileSize(), 0);
    ASSERT_EQ(mmf.GetBase(), nullptr);
}

// Test Case 5: Ensure resources are released upon destruction
TEST_F(VxMemoryMappedFileTest, DestructorReleasesFileHandle) {
    const XText filename = GetFullPath("test.txt");
    CreateFileWithContent(filename, "File to be deleted.");

    {
        std::error_code ec;
        const auto size = std::filesystem::file_size(filename.CStr(), ec);
        ASSERT_FALSE(ec) << "Failed to stat test file for sanity check: " << filename << " (" << XErrorText(ec) << ")";
        ASSERT_GT(size, 0u) << "Sanity check: expected non-empty file.";
    }

    {
        // Create the MMF object in a limited scope
        VxMemoryMappedFile mmf(const_cast<char*>(filename.CStr()));
        ASSERT_TRUE(mmf.IsValid()) << "File must be mapped correctly before testing destruction. ErrorType=" << (int)mmf.GetErrorType() << " FileSize=" << mmf.GetFileSize();
    } // mmf is destroyed here, its destructor runs

    // After the MMF object is destroyed, we should be able to delete the file.
    // If the file handle was not released, this would fail on some operating systems.
    int remove_result = std::remove(filename.CStr());

    ASSERT_EQ(remove_result, 0) << "File could not be deleted, suggesting the file handle was not released by the destructor.";
}

// Test Case 6: Destructor handles an invalid state without crashing
TEST_F(VxMemoryMappedFileTest, DestructorHandlesInvalidStateSafely) {
    // This test ensures that if the MMF object fails to initialize,
    // its destructor can still run without causing a crash (e.g., by trying
    // to close null handles).

    const auto filename = GetFullPath("missing.txt");
    {
        VxMemoryMappedFile mmf(const_cast<char*>(filename.CStr()));
        ASSERT_FALSE(mmf.IsValid());
    } // Destructor runs here
    CreateFileWithContent(filename, "available after failed mapping");
    VxMemoryMappedFile next(const_cast<char*>(filename.CStr()));
    ASSERT_TRUE(next.IsValid());
    EXPECT_EQ(next.GetFileSize(), strlen("available after failed mapping"));
    EXPECT_EQ(memcmp(next.GetBase(), "available after failed mapping", next.GetFileSize()), 0);
}
