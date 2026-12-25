#include "XBuffer.h"
#include "XText.h"
#include "XPathText.h"
#include "gtest/gtest.h"
#include "VxMath.h"
#include "TemporaryDirectory.h"
#include <filesystem>
#include <fstream>


static constexpr size_t kLegacyWindowsPathLimit = 260;

// A test fixture to manage temporary resources like files and windows.
class VxWindowFunctionsTest : public ::testing::Test {
protected:
    void SetUp() override {
        m_originalDir = VxGetCurrentDirectory();
        ASSERT_TRUE(m_directory.IsValid());
        m_tempDir = m_directory.Path();
    }

    void TearDown() override {
        if (!m_originalDir.IsEmpty())
            VxSetCurrentDirectory(m_originalDir.CStr());
        // Clean up the temporary directory
        if (!m_tempDir.empty())
            std::filesystem::remove_all(m_tempDir);

    }

    // Helper to create a file with specific content in our temp directory
    XText CreateTempFile(const XText &filename, const XText &content) {
        std::filesystem::path filePath = m_tempDir / filename.CStr();
        std::ofstream file(filePath);
        file << content;
        file.close();
        return XPathText(filePath);
    }

    TemporaryDirectory m_directory;
    std::filesystem::path m_tempDir;
    XString m_originalDir;
};

// --- Keyboard and Input Tests ---

TEST_F(VxWindowFunctionsTest, ScanCodeToAscii) {
    // Test without shift key
    unsigned char keyState[256] = {0};
    XDWORD scanCodeA = 0x1E; // CKKEY_A / DirectInput-style A
    EXPECT_EQ(VxScanCodeToAscii(scanCodeA, keyState), 'a');

    keyState[0x2A] = 0x80; // CKKEY_LSHIFT
    EXPECT_EQ(VxScanCodeToAscii(scanCodeA, keyState), 'A');

    keyState[0x2A] = 0;
    keyState[0x3A] = 0x01; // CKKEY_CAPITAL toggle bit
    EXPECT_EQ(VxScanCodeToAscii(scanCodeA, keyState), 'A');

    keyState[0x2A] = 0x80;
    EXPECT_EQ(VxScanCodeToAscii(scanCodeA, keyState), 'a');

    keyState[0x3A] = 0;
    EXPECT_EQ(VxScanCodeToAscii(0x02, keyState), '!');

    // Test a non-printable key
    keyState[0x2A] = 0;
    XDWORD scanCodeF1 = 0x3B; // CKKEY_F1 / DirectInput-style F1
    EXPECT_EQ(VxScanCodeToAscii(scanCodeF1, keyState), 0);
}

TEST_F(VxWindowFunctionsTest, ScanCodeToName) {
    char keyName[256];
    // This is highly layout-dependent, but we can test special keys
    XDWORD scanCodeLeft = 0xCB; // CKKEY_LEFT / DirectInput-style Left
    EXPECT_GT(VxScanCodeToName(scanCodeLeft, keyName), 0);
    EXPECT_STREQ(keyName, "Left Arrow");

    EXPECT_GT(VxScanCodeToName(0xC9, keyName), 0);
    EXPECT_STREQ(keyName, "PREVIOUS");

    EXPECT_GT(VxScanCodeToName(0xD1, keyName), 0);
    EXPECT_STREQ(keyName, "NEXT");

    EXPECT_GT(VxScanCodeToName(0x4A, keyName), 0);
    EXPECT_STREQ(keyName, "Numpad -");

    EXPECT_GT(VxScanCodeToName(0x4E, keyName), 0);
    EXPECT_STREQ(keyName, "Numpad +");
}

// --- Cursor Management Tests ---

TEST_F(VxWindowFunctionsTest, CursorFunctions) {
    // These functions' effects are visual and hard to automate a check for.
    // The test ensures they can be called without crashing.
    EXPECT_NO_THROW(VxShowCursor(FALSE));
    EXPECT_NO_THROW(VxShowCursor(TRUE));

    EXPECT_TRUE(VxSetCursor(VXCURSOR_NORMALSELECT));
    EXPECT_TRUE(VxSetCursor(VXCURSOR_BUSY));
    EXPECT_TRUE(VxSetCursor(VXCURSOR_MOVE));
    EXPECT_TRUE(VxSetCursor(VXCURSOR_LINKSELECT));
}

// --- FPU Control Word Tests ---
TEST_F(VxWindowFunctionsTest, FPUControlWord) {
    // Get the initial FPU control word
    XWORD initialFpu = VxGetFPUControlWord();

    // Set it to a known state (e.g., the base state) and then back
    EXPECT_NO_THROW(VxSetBaseFPUControlWord());
    XWORD baseFpu = VxGetFPUControlWord();
    EXPECT_NE(baseFpu, 0); // Should not be zero

    // Restore the initial state
    EXPECT_NO_THROW(VxSetFPUControlWord(initialFpu));
    EXPECT_EQ(VxGetFPUControlWord(), initialFpu);
}

// --- Filesystem and Path Tests ---

TEST_F(VxWindowFunctionsTest, FilesystemOperations) {
    // Test GetTempPath
    XString tempPath = VxGetTempPath();
    EXPECT_FALSE(tempPath.IsEmpty());
    EXPECT_TRUE(std::filesystem::exists(tempPath.CStr()));

    // Test MakeDirectory
    std::filesystem::path newDir = m_tempDir / "NewDirectory";
    EXPECT_TRUE(VxMakeDirectory(XPathText(newDir).CStr()));
    EXPECT_TRUE(std::filesystem::exists(newDir));

    // Test RemoveDirectory on an empty directory
    EXPECT_TRUE(VxRemoveDirectory(XPathText(newDir).CStr()));
    EXPECT_FALSE(std::filesystem::exists(newDir));

    // Test DeleteDirectory on a non-empty directory
    std::filesystem::path parentDir = m_tempDir / "Parent";
    std::filesystem::path childFile = parentDir / "child.txt";
    VxMakeDirectory(XPathText(parentDir).CStr());
    CreateTempFile("Parent/child.txt", "content");
    EXPECT_TRUE(std::filesystem::exists(childFile));
    EXPECT_TRUE(VxDeleteDirectory(XPathText(parentDir).CStr()));
    EXPECT_FALSE(std::filesystem::exists(parentDir));

    // Test CreateFileTree
    std::filesystem::path treePath = m_tempDir / "a" / "b" / "c.txt";
    EXPECT_TRUE(VxCreateFileTree(XPathText(treePath).CStr()));
    EXPECT_TRUE(std::filesystem::exists(treePath.parent_path()));
}

TEST_F(VxWindowFunctionsTest, DeleteDirectoryRemovesTheWholeTree) {
    const std::filesystem::path root = m_tempDir / "Tree";
    std::filesystem::create_directories(root / "a" / "b");
    std::filesystem::create_directories(root / "empty");
    CreateTempFile("Tree/file.txt", "content");
    CreateTempFile("Tree/a/b/read-only.txt", "content");
    std::filesystem::permissions(root / "a" / "b" / "read-only.txt", std::filesystem::perms::owner_read);

    EXPECT_TRUE(VxDeleteDirectory(XPathText(root).CStr()));
    EXPECT_FALSE(std::filesystem::exists(root));
}

TEST_F(VxWindowFunctionsTest, DeleteDirectoryTakesOnlyDirectories) {
    CreateTempFile("file.txt", "content");
    EXPECT_FALSE(VxDeleteDirectory(XPathText(m_tempDir / "file.txt").CStr()));
    EXPECT_TRUE(std::filesystem::exists(m_tempDir / "file.txt"));
    EXPECT_FALSE(VxDeleteDirectory(XPathText(m_tempDir / "missing").CStr()));
    EXPECT_FALSE(VxDeleteDirectory(""));
    EXPECT_FALSE(VxDeleteDirectory(nullptr));
}

TEST_F(VxWindowFunctionsTest, DeleteDirectoryLeavesWhatALinkLeadsTo) {
    std::filesystem::create_directories(m_tempDir / "Kept");
    std::filesystem::create_directories(m_tempDir / "Tree");
    CreateTempFile("Kept/file.txt", "content");
    std::error_code error;
    std::filesystem::create_directory_symlink(m_tempDir / "Kept", m_tempDir / "Tree" / "link", error);
    if (error)
        GTEST_SKIP() << "This user may not create symbolic links";

    EXPECT_TRUE(VxDeleteDirectory(XPathText(m_tempDir / "Tree").CStr()));
    EXPECT_FALSE(std::filesystem::exists(m_tempDir / "Tree"));
    EXPECT_TRUE(std::filesystem::exists(m_tempDir / "Kept" / "file.txt"));
}

TEST_F(VxWindowFunctionsTest, CreateFileTreeFailsWhenIntermediateComponentIsAFile) {
    const std::filesystem::path blocker = m_tempDir / "blocker";
    CreateTempFile("blocker", "content");

    const std::filesystem::path blockedTarget = blocker / "child" / "leaf.txt";
    EXPECT_FALSE(VxCreateFileTree(XPathText(blockedTarget).CStr()));
    EXPECT_TRUE(std::filesystem::is_regular_file(blocker));
    EXPECT_FALSE(std::filesystem::exists(blockedTarget.parent_path()));
}

TEST_F(VxWindowFunctionsTest, CreateFileTreeRejectsEmptyInput) {
    EXPECT_FALSE(VxCreateFileTree(nullptr));
    EXPECT_FALSE(VxCreateFileTree(""));
}

#ifdef _WIN32
TEST_F(VxWindowFunctionsTest, CreateFileTreeAcceptsRootRelativePath) {
    ASSERT_TRUE(VxSetCurrentDirectory(XPathText(m_tempDir).CStr()));
    const std::filesystem::path target = m_tempDir / "root-relative" / "child" / "leaf.txt";
    const XText absolute = XPathText(std::filesystem::absolute(target));
    ASSERT_GE(absolute.Size(), 3u);
    ASSERT_EQ(absolute[1], ':');

    const XText rootRelative = absolute.Substring(2);
    EXPECT_TRUE(VxCreateFileTree(rootRelative.CStr()));
    EXPECT_TRUE(std::filesystem::exists(target.parent_path()));
}
#endif

TEST_F(VxWindowFunctionsTest, CurrentDirectory) {
    XString originalDir = VxGetCurrentDirectory();
    ASSERT_FALSE(originalDir.IsEmpty());

    // Set current directory to our temp path
    ASSERT_TRUE(VxSetCurrentDirectory(XPathText(m_tempDir).CStr()));

    // Verify it was set
    const XText expectedDir = XPathText(m_tempDir);
    XBuffer<char> newDir(4096, '\0');
    ASSERT_TRUE(VxGetCurrentDirectory(newDir.Data(), newDir.Size()));
    EXPECT_TRUE(std::filesystem::equivalent(std::filesystem::path(newDir.Data()), m_tempDir));

    // Restore original directory
    ASSERT_TRUE(VxSetCurrentDirectory(originalDir.CStr()));
}

#ifndef _WIN32
TEST_F(VxWindowFunctionsTest, CurrentDirectoryAcceptsWindowsSeparators) {
    XString originalDir = VxGetCurrentDirectory();
    ASSERT_FALSE(originalDir.IsEmpty());

    std::filesystem::path childDir = m_tempDir / "3D Entities" / "Level";
    std::filesystem::create_directories(childDir);

    XText windowsStylePath = XPathText(childDir);
    for (char &ch : windowsStylePath) {
        if (ch == '/')
            ch = '\\';
    }

    ASSERT_TRUE(VxSetCurrentDirectory(windowsStylePath.CStr()));

    const XText expectedDir = XPathText(childDir);
    XBuffer<char> newDir(4096, '\0');
    ASSERT_TRUE(VxGetCurrentDirectory(newDir.Data(), newDir.Size()));
    EXPECT_TRUE(std::filesystem::equivalent(std::filesystem::path(newDir.Data()), childDir));

    ASSERT_TRUE(VxSetCurrentDirectory(originalDir.CStr()));
}
#endif

TEST_F(VxWindowFunctionsTest, MakePath) {
#ifdef _WIN32
    const char *path = "C:\\Temp";
#else
        const char* path = "/tmp";
#endif
    const char *file = "test.txt";
    std::filesystem::path expectedPath = std::filesystem::path(path) / file;
    const XText expectedText = XPathText(expectedPath);
    XBuffer<char> fullPath(expectedText.Size() + 1u, '\0');

    EXPECT_TRUE(VxMakePath(fullPath.Data(), fullPath.Size(), path, file));
    EXPECT_EQ(std::filesystem::path(fullPath.Data()), expectedPath);
}

TEST_F(VxWindowFunctionsTest, MakePathAcceptsExplicitLongBuffer) {
    XText longDirectory(kLegacyWindowsPathLimit + 16, 'a');
    const char *file = "test.txt";
    const size_t bufferSize = longDirectory.Size() + strlen(file) + 2;
    XBuffer<char> fullPath(bufferSize, '\0');

    EXPECT_TRUE(VxMakePath(fullPath.Data(), fullPath.Size(), longDirectory.CStr(), file));
    EXPECT_GT(strlen(fullPath.Data()), kLegacyWindowsPathLimit);
}

TEST_F(VxWindowFunctionsTest, MakePathWritesXString) {
#ifdef _WIN32
    const char *path = "C:\\Temp";
#else
    const char *path = "/tmp";
#endif
    const char *file = "test.txt";
    std::filesystem::path expectedPath = std::filesystem::path(path) / file;

    XString fullPath;
    EXPECT_TRUE(VxMakePath(fullPath, path, file));
    EXPECT_EQ(std::filesystem::path(fullPath.CStr()), expectedPath);
}

TEST_F(VxWindowFunctionsTest, TestDiskSpace) {
    // Check for a small amount of space (should always be available)
    EXPECT_TRUE(VxTestDiskSpace(XPathText(m_tempDir).CStr(), 1024)); // 1 KB

    // Check for an impossibly large amount of space (should fail)
    // Using ULONG_MAX which is guaranteed to be larger than available disk space.
    // EXPECT_FALSE(VxTestDiskSpace(XPathText(m_tempDir).CStr(), ULONG_MAX));
}

// --- Environment and Module Tests ---

TEST_F(VxWindowFunctionsTest, EnvironmentVariable) {
    const char *varName = "VX_MATH_TEST_VAR";
    const char *varValue = "HelloWorld123";
    XString readValue;

    // Test setting a variable
    ASSERT_TRUE(VxSetEnvironmentVariable(varName, varValue));

    // Test getting the variable
    ASSERT_TRUE(VxGetEnvironmentVariable(varName, readValue));
    EXPECT_STREQ(readValue.CStr(), varValue);

    // Clean up by unsetting the variable
    ASSERT_TRUE(VxSetEnvironmentVariable(varName, nullptr));
    EXPECT_FALSE(VxGetEnvironmentVariable(varName, readValue));
}

TEST_F(VxWindowFunctionsTest, UrlEscaping) {
    XString escapedUrl;
    const char *originalUrl = "http://example.com/a path?q=a&b=c";
    const char *expectedEscaped = "http://example.com/a%20path?q%3da%26b%3dc";

    VxEscapeURL(originalUrl, escapedUrl);
    EXPECT_STREQ(escapedUrl.CStr(), expectedEscaped);

    VxUnEscapeUrl(escapedUrl);
    EXPECT_STREQ(escapedUrl.CStr(), originalUrl);
}

TEST_F(VxWindowFunctionsTest, ModuleFunctions) {
    // Get handle to the current executable
    INSTANCE_HANDLE hMod = VxGetModuleHandle(nullptr);
    ASSERT_NE(hMod, nullptr);

    // Get the file name of the current executable
    XString modulePath = VxGetModuleFileName(hMod);
    ASSERT_FALSE(modulePath.IsEmpty());

    XBuffer<char> moduleBuffer((size_t)modulePath.Length() + 1u, '\0');
    size_t pathLen = VxGetModuleFileName(hMod, moduleBuffer.Data(), moduleBuffer.Size());
    ASSERT_GT(pathLen, 0);
    EXPECT_STREQ(moduleBuffer.Data(), modulePath.CStr());
    EXPECT_TRUE(std::filesystem::exists(modulePath.CStr()));
}

#ifdef _WIN32
TEST_F(VxWindowFunctionsTest, FontLifecycleAndInfo) {
    FONT_HANDLE font = VxCreateFont("Arial", 16, 700, TRUE, TRUE);
    ASSERT_NE(font, nullptr);

    VXFONTINFO info;
    EXPECT_TRUE(VxGetFontInfo(font, info));
    EXPECT_FALSE(info.FaceName.IsEmpty());
    EXPECT_GT(info.Height, 0);
    EXPECT_EQ(info.Weight, 700);
    EXPECT_TRUE(info.Italic);
    EXPECT_TRUE(info.Underline);
    VxDeleteFont(font);
}

TEST_F(VxWindowFunctionsTest, DrawBitmapTextWritesPixelsBackToImage) {
    VxImageDescEx desc;
    desc.Width = 160;
    desc.Height = 40;
    desc.BitsPerPixel = 32;
    desc.BytesPerLine = desc.Width * 4;
    VxBppToMask(desc);
    XBuffer<XDWORD> pixels((size_t)desc.Width * (size_t)desc.Height, 0);
    desc.Image = reinterpret_cast<XBYTE *>(pixels.Data());

    BITMAP_HANDLE bitmap = VxCreateBitmap(desc);
    FONT_HANDLE font = VxCreateFont("Arial", 18, 700, FALSE, FALSE);
    ASSERT_NE(bitmap, nullptr);
    ASSERT_NE(font, nullptr);

    CKRECT rect = {0, 0, desc.Width, desc.Height};
    EXPECT_TRUE(VxDrawBitmapText(bitmap, font, "NeMo2", &rect,
                                 VXTEXT_LEFT | VXTEXT_VCENTER, 0x00000000, 0xFFFFFFFF));
    EXPECT_TRUE(VxCopyBitmap(bitmap, desc));

    size_t coloredPixels = 0;
    for (size_t i = 0; i < pixels.Size(); ++i) {
        if ((pixels[i] & 0x00FFFFFFu) != 0)
            ++coloredPixels;
    }
    EXPECT_GT(coloredPixels, 0u);

    VxDeleteFont(font);
    VxDeleteBitmap(bitmap);
}
#endif
