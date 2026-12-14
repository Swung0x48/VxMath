#include "XText.h"
#include "XSortedArray.h"
#include "XPathText.h"
#include "gtest/gtest.h"
#include "VxMath.h"
#include "TemporaryDirectory.h"


#include <fstream>
#include <filesystem> // For modern filesystem operations in the test fixture
#include <algorithm>
#include <chrono>
#include <thread>

static constexpr size_t kLegacyWindowsPathLimit = 260;

// Helper to create a file
void CreateEmptyFile(const std::filesystem::path &path) {
    std::ofstream outfile(path);
    outfile.close();
}

static std::filesystem::path ToLongFilesystemPath(const std::filesystem::path &path) {
#if defined(_WIN32)
    XText absolute = XPathText(std::filesystem::absolute(path));
    std::replace(absolute.begin(), absolute.end(), '/', '\\');
    if (absolute.Find("\\\\?\\") != 0)
        absolute = "\\\\?\\" + absolute;
    return std::filesystem::path(absolute.CStr());
#else
    return path;
#endif
}

static XText ToParserPath(const std::filesystem::path &path) {
#if defined(_WIN32)
    return XPathText(ToLongFilesystemPath(path));
#else
    return XPathText(path);
#endif
}

static std::filesystem::path BuildDeepDirectory(const std::filesystem::path &root, const char *leafName) {
    std::filesystem::path dir = root;
    int index = 0;
    while (ToParserPath(dir / leafName).Size() <= kLegacyWindowsPathLimit + 32) {
        dir /= (XText("segment_") + XNumberText(index++) + "_" + XText(32, 'x')).CStr();
    }
    return dir;
}

// Test Fixture for CKDirectoryParser which requires a real filesystem
class DirectoryParserTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a temporary directory structure for testing
        // test_root/
        //   file1.txt
        //   file2.log
        //   image.JPG
        //   sub/
        //     subfile.txt
        //     another.log
        //   empty_sub/
        ASSERT_TRUE(m_directory.IsValid());
        m_rootDir = m_directory.Path();

        m_subDir = m_rootDir / "sub";
        std::filesystem::create_directory(m_subDir);

        m_emptySubDir = m_rootDir / "empty_sub";
        std::filesystem::create_directory(m_emptySubDir);

        CreateEmptyFile(m_rootDir / "file1.txt");
        CreateEmptyFile(m_rootDir / "file2.log");
        CreateEmptyFile(m_rootDir / "image.JPG"); // Note: uppercase extension
        CreateEmptyFile(m_subDir / "subfile.txt");
        CreateEmptyFile(m_subDir / "another.log");

        m_rootDirStr = XPathText(m_rootDir);
        m_subDirStr = XPathText(m_subDir);
        m_emptySubDirStr = XPathText(m_emptySubDir);
    }

    void TearDown() override {
        std::error_code ec;
        if (!m_rootDir.empty())
            std::filesystem::remove_all(ToLongFilesystemPath(m_rootDir), ec);
    }

    // Helper to collect all files found by the parser
    XSortedSet<XText> CollectFiles(CKDirectoryParser &parser) {
        XSortedSet<XText> foundFiles;
        const char *file;
        while ((file = parser.GetNextFile()) != nullptr) {
            XText filePath(file);
            // Normalize path separators for consistent comparison
            // std::replace(filePath.begin(), filePath.end(), '\\', '/');
            foundFiles.Insert(filePath);
        }
        return foundFiles;
    }

    TemporaryDirectory m_directory;
    std::filesystem::path m_rootDir;
    std::filesystem::path m_subDir;
    std::filesystem::path m_emptySubDir;
    XText m_rootDirStr;
    XText m_subDirStr;
    XText m_emptySubDirStr;
};


// --- CKPathSplitter Tests ---

TEST(PathSplitterTest, FullPath) {
    char path[] = "C:\\Users\\Test\\file.txt";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "C:");
    ASSERT_STREQ(splitter.GetDir(), "\\Users\\Test\\");
    ASSERT_STREQ(splitter.GetName(), "file");
    ASSERT_STREQ(splitter.GetExtension(), ".txt");
}

TEST(PathSplitterTest, UNCPath) {
    char path[] = "\\\\Server\\Share\\file.zip";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "");
    // Note: _splitpath behavior with UNC
    ASSERT_STREQ(splitter.GetDir(), "\\\\Server\\Share\\");
    ASSERT_STREQ(splitter.GetName(), "file");
    ASSERT_STREQ(splitter.GetExtension(), ".zip");
}

TEST(PathSplitterTest, RelativePath) {
    char path[] = "..\\data\\model.nmo";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "");
    ASSERT_STREQ(splitter.GetDir(), "..\\data\\");
    ASSERT_STREQ(splitter.GetName(), "model");
    ASSERT_STREQ(splitter.GetExtension(), ".nmo");
}

TEST(PathSplitterTest, FilenameOnly) {
    char path[] = "myfile.dat";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "");
    ASSERT_STREQ(splitter.GetDir(), "");
    ASSERT_STREQ(splitter.GetName(), "myfile");
    ASSERT_STREQ(splitter.GetExtension(), ".dat");
}

TEST(PathSplitterTest, PathWithoutExtension) {
    char path[] = "D:\\Temp\\MyFile";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "D:");
    ASSERT_STREQ(splitter.GetDir(), "\\Temp\\");
    ASSERT_STREQ(splitter.GetName(), "MyFile");
    ASSERT_STREQ(splitter.GetExtension(), "");
}

TEST(PathSplitterTest, PathWithDotInName) {
    char path[] = "E:\\backup.v1.0.zip";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "E:");
    ASSERT_STREQ(splitter.GetDir(), "\\");
    ASSERT_STREQ(splitter.GetName(), "backup.v1.0");
    ASSERT_STREQ(splitter.GetExtension(), ".zip");
}

TEST(PathSplitterTest, PathEndingWithSlash) {
    char path[] = "C:\\MyDir\\";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "C:");
    ASSERT_STREQ(splitter.GetDir(), "\\MyDir\\");
    ASSERT_STREQ(splitter.GetName(), "");
    ASSERT_STREQ(splitter.GetExtension(), "");
}

TEST(PathSplitterTest, EmptyPath) {
    char path[] = "";
    CKPathSplitter splitter(path);
    ASSERT_STREQ(splitter.GetDrive(), "");
    ASSERT_STREQ(splitter.GetDir(), "");
    ASSERT_STREQ(splitter.GetName(), "");
    ASSERT_STREQ(splitter.GetExtension(), "");
}

// --- CKPathMaker Tests ---

TEST(PathMakerTest, AllComponents) {
    CKPathMaker maker("C:", "\\Dir\\", "File", ".ext");
    ASSERT_STREQ(maker.GetFileName(), "C:\\Dir\\File.ext");
}

TEST(PathMakerTest, NoDrive) {
    CKPathMaker maker(nullptr, "\\Dir\\", "File", ".ext");
    ASSERT_STREQ(maker.GetFileName(), "\\Dir\\File.ext");
}

TEST(PathMakerTest, NoDirectory) {
    CKPathMaker maker("C:", nullptr, "File", ".ext");
    ASSERT_STREQ(maker.GetFileName(), "C:File.ext");
}

TEST(PathMakerTest, NoExtension) {
    CKPathMaker maker("C:", "\\Dir\\", "File", nullptr);
    ASSERT_STREQ(maker.GetFileName(), "C:\\Dir\\File");
}

TEST(PathMakerTest, OnlyFilename) {
    CKPathMaker maker(nullptr, nullptr, "File", nullptr);
    ASSERT_STREQ(maker.GetFileName(), "File");
}

TEST(PathMakerTest, LongPathIsNotTruncated) {
    XString directory = "\\Dir\\";
    while (directory.Length() <= kLegacyWindowsPathLimit + 32) {
        directory << "segment_with_long_name\\";
    }

    CKPathMaker maker("C:", directory.CStr(), "File", ".ext");

    XString expected = "C:";
    expected << directory << "File.ext";
    ASSERT_GT(expected.Length(), kLegacyWindowsPathLimit);
    ASSERT_STREQ(maker.GetFileName(), expected.CStr());
}

TEST(PathMakerTest, CopyOwnsFileName) {
    CKPathMaker maker("C:", "\\Dir\\", "File", ".ext");
    CKPathMaker copy(maker);
    CKPathMaker assigned(nullptr, nullptr, "Other", nullptr);
    assigned = maker;

    ASSERT_STREQ(copy.GetFileName(), "C:\\Dir\\File.ext");
    ASSERT_STREQ(assigned.GetFileName(), "C:\\Dir\\File.ext");
}

// --- CKFileExtension Tests ---

TEST(FileExtensionTest, Construction) {
    ASSERT_STREQ((char*)CKFileExtension(".txt"), "txt");
    ASSERT_STREQ((char*)CKFileExtension("bmp"), "bmp");
    ASSERT_STREQ((char*)CKFileExtension(".jpeg"), "jpe"); // Truncation
    ASSERT_STREQ((char*)CKFileExtension(""), "");
    ASSERT_STREQ((char*)CKFileExtension(nullptr), "");
}

TEST(FileExtensionTest, Comparison) {
    CKFileExtension ext1(".TXT");
    CKFileExtension ext2("txt");
    CKFileExtension ext3("tXt");
    CKFileExtension ext4("bmp");

    ASSERT_NE(ext1.operator==(ext2), 0);
    ASSERT_NE(ext2.operator==(ext3), 0);
    ASSERT_EQ(ext1.operator==(ext4), 0);
}

// --- CKDirectoryParser Tests ---

TEST_F(DirectoryParserTest, NonRecursive_AllFiles) {
    CKDirectoryParser parser(m_rootDirStr.CStr(), "*.*", FALSE);
    auto files = CollectFiles(parser);

    ASSERT_EQ(files.Size(), 3);
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "file1.txt"))));
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "file2.log"))));
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "image.JPG"))));
}

TEST_F(DirectoryParserTest, NonRecursive_SpecificMask) {
    CKDirectoryParser parser(const_cast<char *>(m_rootDirStr.CStr()), "*.txt", FALSE);
    auto files = CollectFiles(parser);

    ASSERT_EQ(files.Size(), 1);
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "file1.txt"))));
}

TEST_F(DirectoryParserTest, NonRecursive_LongPathIsNotTruncated) {
    const char *leafName = "long_file.txt";
    std::filesystem::path longDir = BuildDeepDirectory(m_rootDir / "long_non_recursive", leafName);
    std::filesystem::path longFile = longDir / leafName;

    std::error_code ec;
    std::filesystem::create_directories(ToLongFilesystemPath(longDir), ec);
    ASSERT_FALSE(ec) << "Failed to prepare long directory: " << XErrorText(ec);

    std::ofstream outfile(ToLongFilesystemPath(longFile));
    ASSERT_TRUE(outfile) << "Failed to prepare long file";
    outfile.close();

    const XText parserDir = ToParserPath(longDir);
    const XText expectedFile = ToParserPath(longFile);
    ASSERT_GT(expectedFile.Size(), kLegacyWindowsPathLimit);

    CKDirectoryParser parser(parserDir.CStr(), "*.txt", FALSE);
    const char *file = parser.GetNextFile();

    ASSERT_NE(file, nullptr);
    EXPECT_STREQ(file, expectedFile.CStr());
}

TEST_F(DirectoryParserTest, Recursive_AllFiles) {
    CKDirectoryParser parser(const_cast<char *>(m_rootDirStr.CStr()), "*.*", TRUE);
    auto files = CollectFiles(parser);

    ASSERT_EQ(files.Size(), 5);
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "file1.txt"))));
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "file2.log"))));
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "image.JPG"))));
    ASSERT_TRUE(files.Contains(XPathText((m_subDir / "subfile.txt"))));
    ASSERT_TRUE(files.Contains(XPathText((m_subDir / "another.log"))));
}

TEST_F(DirectoryParserTest, Recursive_LongPathIsNotTruncated) {
    const char *leafName = "nested_long_file.txt";
    std::filesystem::path root = m_rootDir / "long_recursive";
    std::filesystem::path longDir = BuildDeepDirectory(root, leafName);
    std::filesystem::path longFile = longDir / leafName;

    std::error_code ec;
    std::filesystem::create_directories(ToLongFilesystemPath(longDir), ec);
    ASSERT_FALSE(ec) << "Failed to prepare long directory: " << XErrorText(ec);

    std::ofstream outfile(ToLongFilesystemPath(longFile));
    ASSERT_TRUE(outfile) << "Failed to prepare long file";
    outfile.close();

    const XText parserRoot = ToParserPath(root);
    const XText expectedFile = ToParserPath(longFile);
    ASSERT_GT(expectedFile.Size(), kLegacyWindowsPathLimit);

    CKDirectoryParser parser(parserRoot.CStr(), "*.txt", TRUE);
    auto files = CollectFiles(parser);

    ASSERT_EQ(files.Size(), 1);
    EXPECT_TRUE(files.Contains(expectedFile));
}

TEST_F(DirectoryParserTest, Recursive_SpecificMaskAndCase) {
    // The mask should be case-insensitive on Windows
    CKDirectoryParser parser(const_cast<char *>(m_rootDirStr.CStr()), "*.jpg", TRUE);
    auto files = CollectFiles(parser);

    ASSERT_EQ(files.Size(), 1);
    ASSERT_TRUE(files.Contains(XPathText((m_rootDir / "image.JPG"))));
}

TEST_F(DirectoryParserTest, ParseEmptyDirectory) {
    CKDirectoryParser parser(const_cast<char *>(m_emptySubDirStr.CStr()), "*.*", TRUE);
    auto files = CollectFiles(parser);
    ASSERT_EQ(files.Size(), 0);
}

TEST_F(DirectoryParserTest, ParseInvalidDirectory) {
    CKDirectoryParser parser("non_existent_directory_12345", "*.*", FALSE);
    auto files = CollectFiles(parser);
    ASSERT_EQ(files.Size(), 0);
}

TEST_F(DirectoryParserTest, Reset_RescansSameDirectory) {
    CKDirectoryParser parser(const_cast<char *>(m_rootDirStr.CStr()), "*.log", FALSE);

    // First scan
    auto files1 = CollectFiles(parser);
    ASSERT_EQ(files1.Size(), 1);
    ASSERT_TRUE(files1.Contains(XPathText((m_rootDir / "file2.log"))));

    // After reset, should find the same file again
    parser.Reset();
    auto files2 = CollectFiles(parser);
    ASSERT_EQ(files2.Size(), 1);
    ASSERT_TRUE(files2.Contains(XPathText((m_rootDir / "file2.log"))));
}

TEST_F(DirectoryParserTest, Reset_ToNewDirectory) {
    CKDirectoryParser parser(const_cast<char *>(m_rootDirStr.CStr()), "*.txt", FALSE);

    // Scan root
    auto files1 = CollectFiles(parser);
    ASSERT_EQ(files1.Size(), 1);

    // Reset to scan sub-directory
    parser.Reset(const_cast<char *>(m_subDirStr.CStr()), "*.txt", FALSE);
    auto files2 = CollectFiles(parser);
    ASSERT_EQ(files2.Size(), 1);
    ASSERT_TRUE(files2.Contains(XPathText((m_subDir / "subfile.txt"))));
}

// =============================================================================
// Main function to run all tests
