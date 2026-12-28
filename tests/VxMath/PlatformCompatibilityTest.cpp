#include "XBuffer.h"
#include "XText.h"
#include "XPathText.h"
#include <gtest/gtest.h>
#include "VxMath.h"
#include "TemporaryDirectory.h"
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>


#ifdef __ANDROID__
#include <SDL3/SDL_system.h>
#include "VxMemoryMappedFile.h"

TEST(AndroidPaths, CommandLineNeedsNoActivity) {
    if (SDL_GetAndroidJNIEnv()) GTEST_SKIP();
    EXPECT_EQ(VXOS_LINUXX86, VxGetOs());
    EXPECT_GT(VxGetTempPath().Length(), 0);
    char base[4096];
    ASSERT_TRUE(VxGetApplicationBasePath(base, sizeof(base)));
    XString file = VxGetModuleFileName(nullptr);
    ASSERT_EQ(0, strncmp(file.CStr(), base, strlen(base)));
    VxMemoryMappedFile executable(file.CStr());
    EXPECT_TRUE(executable.IsValid());
    VxMemoryMappedFile missing("missing-directory/no-such-file.cmo");
    EXPECT_EQ(VxMMF_FileOpen, missing.GetErrorType());
}
#endif

static constexpr size_t kLegacyWindowsPathLimit = 260;

struct VxDirectoryTestContext {
    XBuffer<XText> names;
};

static XBOOL CollectEntry(const VxDirectoryEntry *entry, void *userData) {
    VxDirectoryTestContext *context = static_cast<VxDirectoryTestContext *>(userData);
    context->names.PushBack(entry->Name.CStr());
    return TRUE;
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

static XText ToRuntimePath(const std::filesystem::path &path) {
#if defined(_WIN32)
    return XPathText(ToLongFilesystemPath(path));
#else
    return XPathText(path);
#endif
}

class VxPlatformDirectoryTest : public testing::Test {
protected:
    void SetUp() override {
        ASSERT_TRUE(m_directory.IsValid());
        m_root = m_directory.Path();
    }

    void TearDown() override {
        std::error_code error;
        if (!m_root.empty())
            std::filesystem::remove_all(ToLongFilesystemPath(m_root), error);
    }

    TemporaryDirectory m_directory;
    std::filesystem::path m_root;
};

static std::filesystem::path BuildLongDirectory(const std::filesystem::path &root, const char *leafName) {
    std::filesystem::path dir = root;
    int index = 0;
    while (ToRuntimePath(dir / leafName).Size() <= kLegacyWindowsPathLimit + 32) {
        dir /= (XText("segment ") + XNumberText(index++) + "_" + XText(32, 'x')).CStr();
    }
    return dir;
}

static const char *kVxConfigTestBase = "Software\\Virtools\\UserConfig\\NeMo2Test";

static XBuffer<char> MakeRegistryFilePathBuffer() {
    XString configPath;
    if (!VxGetUserConfigPath(nullptr, configPath))
        return XBuffer<char>();

    XString registryPath = configPath;
    registryPath << "registry.ini";
    return XBuffer<char>((size_t)registryPath.Length() + 1u, '\0');
}

static XBOOL LoadRegistryConfig(VxConfiguration &config) {
    XBuffer<char> path = MakeRegistryFilePathBuffer();
    if (path.IsEmpty() || !VxConfig::GetRegistryFilePath(path.Data(), path.Size()))
        return FALSE;
    XString error;
    int line = 0;
    return config.BuildFromFile(path.Data(), line, error);
}

TEST(VxConfigRegistryTest, TypedRoundTripAndDelete) {
    VxConfig config(VXCONFIG_ROOT_CURRENT_USER, kVxConfigTestBase);
    config.DeleteSection("Unit/Registry");
    config.DeleteSection("Unit\\Registry");
    config.OpenSection("Unit\\Registry", VxConfig::WRITE);
    config.WriteStringEntry("StringValue", "NeMo2");
    config.WriteIntegerEntry("IntegerValue", 42);
    config.WriteFloatEntry("FloatValue", 3.5f);
    config.WriteBooleanEntry("BooleanValue", TRUE);
    config.CloseSection("Unit\\Registry");

    config.OpenSection("Unit\\Registry", VxConfig::READ);
    char stringValue[64] = {0};
    int integerValue = 0;
    float floatValue = 0.0f;
    XBOOL booleanValue = FALSE;
    EXPECT_TRUE(config.ReadStringEntry("StringValue", stringValue, sizeof(stringValue)));
    EXPECT_STREQ(stringValue, "NeMo2");
    EXPECT_TRUE(config.ReadIntegerEntry("IntegerValue", &integerValue));
    EXPECT_EQ(integerValue, 42);
    EXPECT_TRUE(config.ReadFloatEntry("FloatValue", &floatValue));
    EXPECT_FLOAT_EQ(floatValue, 3.5f);
    EXPECT_TRUE(config.ReadBooleanEntry("BooleanValue", &booleanValue));
    EXPECT_TRUE(booleanValue);
    EXPECT_TRUE(config.EntryExists("StringValue"));

    VxConfigValueType type = VXCONFIG_VALUE_STRING;
    ASSERT_TRUE(config.GetEntryType("StringValue", &type));
    EXPECT_EQ(type, VXCONFIG_VALUE_STRING);
    ASSERT_TRUE(config.GetEntryType("IntegerValue", &type));
    EXPECT_EQ(type, VXCONFIG_VALUE_INTEGER);
    ASSERT_TRUE(config.GetEntryType("FloatValue", &type));
    EXPECT_EQ(type, VXCONFIG_VALUE_FLOAT);
    ASSERT_TRUE(config.GetEntryType("BooleanValue", &type));
    EXPECT_EQ(type, VXCONFIG_VALUE_BOOLEAN);

    config.CloseSection("Unit\\Registry");
    config.OpenSection("Unit\\Registry", VxConfig::WRITE);
    EXPECT_TRUE(config.DeleteEntry("StringValue"));
    config.CloseSection("Unit\\Registry");
    config.OpenSection("Unit\\Registry", VxConfig::READ);
    EXPECT_FALSE(config.EntryExists("StringValue"));
    config.CloseSection("Unit\\Registry");
    config.DeleteSection("Unit\\Registry");
}

TEST(VxConfigRegistryTest, ValuesPersistAcrossInstances) {
    {
        VxConfig writer(VXCONFIG_ROOT_CURRENT_USER, kVxConfigTestBase);
        writer.DeleteSection("Unit/CrossInstance");
        writer.OpenSection("Unit/CrossInstance", VxConfig::WRITE);
        writer.WriteStringEntry("PersistedString", "stored");
        writer.WriteIntegerEntry("PersistedInteger", 1234);
    }

    VxConfig reader(VXCONFIG_ROOT_CURRENT_USER, kVxConfigTestBase);
    reader.OpenSection("Unit/CrossInstance", VxConfig::READ);
    char stringValue[64] = {0};
    int integerValue = 0;
    EXPECT_TRUE(reader.ReadStringEntry("PersistedString", stringValue, sizeof(stringValue)));
    EXPECT_STREQ(stringValue, "stored");
    EXPECT_TRUE(reader.ReadIntegerEntry("PersistedInteger", &integerValue));
    EXPECT_EQ(integerValue, 1234);
    reader.DeleteSection("Unit/CrossInstance");
}

TEST(VxConfigRegistryTest, SlashSectionsAreDistinctFromBackslashHierarchy) {
    VxConfig config(VXCONFIG_ROOT_CURRENT_USER, kVxConfigTestBase);
    config.DeleteSection("Unit/SlashBackslash");
    config.OpenSection("Unit/SlashBackslash", VxConfig::WRITE);
    config.WriteBooleanEntry("SharedSectionValue", TRUE);
    config.CloseSection("Unit/SlashBackslash");

    config.OpenSection("Unit\\SlashBackslash", VxConfig::READ);
    XBOOL value = FALSE;
    EXPECT_FALSE(config.ReadBooleanEntry("SharedSectionValue", &value));
    config.CloseSection("Unit\\SlashBackslash");
    config.OpenSection("Unit/SlashBackslash", VxConfig::READ);
    EXPECT_TRUE(config.ReadBooleanEntry("SharedSectionValue", &value));
    EXPECT_TRUE(value);
    config.DeleteSection("Unit/SlashBackslash");
    config.DeleteSection("Unit\\SlashBackslash");
}

TEST(VxConfigRegistryTest, DeletingEntryRemovesTypeMetadata) {
    VxConfig config(VXCONFIG_ROOT_CURRENT_USER, kVxConfigTestBase);
    config.DeleteSection("Unit/DeleteMetadata");
    config.OpenSection("Unit/DeleteMetadata", VxConfig::WRITE);
    config.WriteIntegerEntry("DeleteMetadataValue", 7);

    VxConfiguration registry;
    ASSERT_TRUE(LoadRegistryConfig(registry));
    VxConfigurationSection *section = registry.GetSubSection(
        "CurrentUser.Software.Virtools.UserConfig.NeMo2Test.Unit%2FDeleteMetadata", TRUE);
    ASSERT_NE(section, nullptr);
    ASSERT_NE(section->GetEntry("DeleteMetadataValue"), nullptr);
    ASSERT_NE(section->GetEntry("DeleteMetadataValue.type"), nullptr);

    EXPECT_TRUE(config.DeleteEntry("DeleteMetadataValue"));
    ASSERT_TRUE(LoadRegistryConfig(registry));
    section = registry.GetSubSection(
        "CurrentUser.Software.Virtools.UserConfig.NeMo2Test.Unit%2FDeleteMetadata", TRUE);
    ASSERT_NE(section, nullptr);
    EXPECT_EQ(section->GetEntry("DeleteMetadataValue"), nullptr);
    EXPECT_EQ(section->GetEntry("DeleteMetadataValue.type"), nullptr);
    config.DeleteSection("Unit/DeleteMetadata");
}

TEST(VxConfigRegistryTest, RegistryFilePathUsesDefaultProfile) {
    XBuffer<char> path = MakeRegistryFilePathBuffer();
    ASSERT_FALSE(path.IsEmpty());
    ASSERT_TRUE(VxConfig::GetRegistryFilePath(path.Data(), path.Size()));
    const XText registryPath(path.Data());
    EXPECT_NE(registryPath.Find("NeMo2"), XText::NPos);
    EXPECT_NE(registryPath.Find("registry.ini"), XText::NPos);
}

TEST(VxConfigRegistryTest, RegistryFilePathRejectsSmallBufferWithoutOverflow) {
    XBuffer<char> storage(256, 'Z');
    char *path = storage.Data() + 32;

    EXPECT_FALSE(VxConfig::GetRegistryFilePath(path, 4));
    for (size_t i = 0; i < storage.Size(); ++i)
        EXPECT_EQ(storage[i], 'Z') << "Unexpected write at offset " << i;
}

TEST(VxPlatformFunctionsTest, CurrentDirectoryAndApplicationBasePathAreSeparate) {
    XString currentDirectory = VxGetCurrentDirectory();
    ASSERT_FALSE(currentDirectory.IsEmpty());

    XString modulePath = VxGetModuleFileName(nullptr);
    ASSERT_FALSE(modulePath.IsEmpty());

    XBuffer<char> base((size_t)modulePath.Length() + 1u, '\0');
    ASSERT_TRUE(VxGetApplicationBasePath(base.Data(), base.Size()));
    EXPECT_TRUE(std::filesystem::exists(currentDirectory.CStr()));
    EXPECT_TRUE(std::filesystem::exists(base.Data()));
}

TEST_F(VxPlatformDirectoryTest, FileDirectoryCopyDeleteAndList) {
    const auto &root = m_root;

    const std::filesystem::path src = root / "source.txt";
    const std::filesystem::path dst = root / "copy.txt";
    {
        std::ofstream file(src);
        file << "content";
    }

    ASSERT_TRUE(VxDirectoryExists(XPathText(root).CStr()));
    ASSERT_TRUE(VxFileExists(XPathText(src).CStr()));
    ASSERT_TRUE(VxCopyFile(XPathText(src).CStr(), XPathText(dst).CStr(), TRUE));
    ASSERT_TRUE(VxFileExists(XPathText(dst).CStr()));

    VxDirectoryTestContext context;
    ASSERT_TRUE(VxListDirectory(XPathText(root).CStr(), "*.txt", FALSE, CollectEntry, &context));
    EXPECT_GE(context.names.Size(), 2u);

    EXPECT_TRUE(VxDeleteFile(XPathText(dst).CStr()));
    EXPECT_FALSE(VxFileExists(XPathText(dst).CStr()));
}

TEST_F(VxPlatformDirectoryTest, ListDirectoryHandlesLongDirectoryPath) {
    const auto &root = m_root;
    const std::filesystem::path longDir = BuildLongDirectory(root, "listed.txt");
    std::error_code error;
    std::filesystem::create_directories(ToLongFilesystemPath(longDir), error);
    ASSERT_FALSE(error) << "Failed to create long test directory: " << XErrorText(error);

    const std::filesystem::path file = longDir / "listed.txt";
    {
        std::ofstream stream(ToLongFilesystemPath(file), std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(stream);
        stream << "content";
    }

    VxDirectoryTestContext context;
    ASSERT_TRUE(VxListDirectory(ToRuntimePath(longDir).CStr(), "*.txt", FALSE, CollectEntry, &context));
    EXPECT_NE(std::find(context.names.begin(), context.names.end(), "listed.txt"), context.names.end());
}

TEST(VxPlatformFunctionsTest, MemoryStatusAvailable) {
    VxMemoryStatus status;
    ASSERT_TRUE(VxGetMemoryStatus(&status));
    EXPECT_GT(status.TotalPhysical, 0u);
}
