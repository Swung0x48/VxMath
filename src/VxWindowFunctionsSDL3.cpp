/**
 * @file VxWindowFunctionsSDL3.cpp
 * @brief SDL3 implementation of VxWindowFunctions for portable system utilities.
 *
 * This implementation uses SDL3's APIs for file system operations, environment
 * variables, and provides portable implementations or stubs for platform-specific
 * window and bitmap functions.
 */

#include "VxWindowFunctions.h"
#include "VxPathEncoding.h"
#include "VxUserConfigInternal.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_filesystem.h>
#include <SDL3/SDL_keyboard.h>
#include <SDL3/SDL_mouse.h>

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>

// Platform-specific includes for fallback functionality
#ifdef _WIN32
#   ifndef WIN32_LEAN_AND_MEAN
#       define WIN32_LEAN_AND_MEAN
#   endif
#   include <Windows.h>
#   include <direct.h>
#   include <wchar.h>
#   include <wctype.h>
#   if defined(_MSC_VER)
#       include <float.h>
#   endif
#else
#   include <unistd.h>
#   include <sys/stat.h>
#   include <sys/statvfs.h>
#   include <dirent.h>
#   include <dlfcn.h>
#   include <fnmatch.h>
#   include <limits.h>
#   ifndef PATH_MAX
#       define PATH_MAX 4096
#   endif
#endif

#include "XString.h"
#include "VxColor.h"
#include "VxImageDescEx.h"
#include "VxMath.h"

// ============================================================================
// Keyboard Functions
// ============================================================================

static SDL_Scancode VxScanCodeToSdlScancode(XDWORD scancode) {
    switch (scancode) {
    case 0x01: return SDL_SCANCODE_ESCAPE;
    case 0x02: return SDL_SCANCODE_1;
    case 0x03: return SDL_SCANCODE_2;
    case 0x04: return SDL_SCANCODE_3;
    case 0x05: return SDL_SCANCODE_4;
    case 0x06: return SDL_SCANCODE_5;
    case 0x07: return SDL_SCANCODE_6;
    case 0x08: return SDL_SCANCODE_7;
    case 0x09: return SDL_SCANCODE_8;
    case 0x0A: return SDL_SCANCODE_9;
    case 0x0B: return SDL_SCANCODE_0;
    case 0x0C: return SDL_SCANCODE_MINUS;
    case 0x0D: return SDL_SCANCODE_EQUALS;
    case 0x0E: return SDL_SCANCODE_BACKSPACE;
    case 0x0F: return SDL_SCANCODE_TAB;
    case 0x10: return SDL_SCANCODE_Q;
    case 0x11: return SDL_SCANCODE_W;
    case 0x12: return SDL_SCANCODE_E;
    case 0x13: return SDL_SCANCODE_R;
    case 0x14: return SDL_SCANCODE_T;
    case 0x15: return SDL_SCANCODE_Y;
    case 0x16: return SDL_SCANCODE_U;
    case 0x17: return SDL_SCANCODE_I;
    case 0x18: return SDL_SCANCODE_O;
    case 0x19: return SDL_SCANCODE_P;
    case 0x1A: return SDL_SCANCODE_LEFTBRACKET;
    case 0x1B: return SDL_SCANCODE_RIGHTBRACKET;
    case 0x1C: return SDL_SCANCODE_RETURN;
    case 0x1D: return SDL_SCANCODE_LCTRL;
    case 0x1E: return SDL_SCANCODE_A;
    case 0x1F: return SDL_SCANCODE_S;
    case 0x20: return SDL_SCANCODE_D;
    case 0x21: return SDL_SCANCODE_F;
    case 0x22: return SDL_SCANCODE_G;
    case 0x23: return SDL_SCANCODE_H;
    case 0x24: return SDL_SCANCODE_J;
    case 0x25: return SDL_SCANCODE_K;
    case 0x26: return SDL_SCANCODE_L;
    case 0x27: return SDL_SCANCODE_SEMICOLON;
    case 0x28: return SDL_SCANCODE_APOSTROPHE;
    case 0x29: return SDL_SCANCODE_GRAVE;
    case 0x2A: return SDL_SCANCODE_LSHIFT;
    case 0x2B: return SDL_SCANCODE_BACKSLASH;
    case 0x2C: return SDL_SCANCODE_Z;
    case 0x2D: return SDL_SCANCODE_X;
    case 0x2E: return SDL_SCANCODE_C;
    case 0x2F: return SDL_SCANCODE_V;
    case 0x30: return SDL_SCANCODE_B;
    case 0x31: return SDL_SCANCODE_N;
    case 0x32: return SDL_SCANCODE_M;
    case 0x33: return SDL_SCANCODE_COMMA;
    case 0x34: return SDL_SCANCODE_PERIOD;
    case 0x35: return SDL_SCANCODE_SLASH;
    case 0x36: return SDL_SCANCODE_RSHIFT;
    case 0x37: return SDL_SCANCODE_KP_MULTIPLY;
    case 0x38: return SDL_SCANCODE_LALT;
    case 0x39: return SDL_SCANCODE_SPACE;
    case 0x3A: return SDL_SCANCODE_CAPSLOCK;
    case 0x3B: return SDL_SCANCODE_F1;
    case 0x3C: return SDL_SCANCODE_F2;
    case 0x3D: return SDL_SCANCODE_F3;
    case 0x3E: return SDL_SCANCODE_F4;
    case 0x3F: return SDL_SCANCODE_F5;
    case 0x40: return SDL_SCANCODE_F6;
    case 0x41: return SDL_SCANCODE_F7;
    case 0x42: return SDL_SCANCODE_F8;
    case 0x43: return SDL_SCANCODE_F9;
    case 0x44: return SDL_SCANCODE_F10;
    case 0x45: return SDL_SCANCODE_NUMLOCKCLEAR;
    case 0x46: return SDL_SCANCODE_SCROLLLOCK;
    case 0x47: return SDL_SCANCODE_KP_7;
    case 0x48: return SDL_SCANCODE_KP_8;
    case 0x49: return SDL_SCANCODE_KP_9;
    case 0x4A: return SDL_SCANCODE_KP_MINUS;
    case 0x4B: return SDL_SCANCODE_KP_4;
    case 0x4C: return SDL_SCANCODE_KP_5;
    case 0x4D: return SDL_SCANCODE_KP_6;
    case 0x4E: return SDL_SCANCODE_KP_PLUS;
    case 0x4F: return SDL_SCANCODE_KP_1;
    case 0x50: return SDL_SCANCODE_KP_2;
    case 0x51: return SDL_SCANCODE_KP_3;
    case 0x52: return SDL_SCANCODE_KP_0;
    case 0x53: return SDL_SCANCODE_KP_PERIOD;
    case 0x57: return SDL_SCANCODE_F11;
    case 0x58: return SDL_SCANCODE_F12;
    case 0x8D: return SDL_SCANCODE_KP_EQUALS;
    case 0x9C: return SDL_SCANCODE_KP_ENTER;
    case 0x9D: return SDL_SCANCODE_RCTRL;
    case 0xB3: return SDL_SCANCODE_KP_COMMA;
    case 0xB5: return SDL_SCANCODE_KP_DIVIDE;
    case 0xB7: return SDL_SCANCODE_PRINTSCREEN;
    case 0xB8: return SDL_SCANCODE_RALT;
    case 0xC7: return SDL_SCANCODE_HOME;
    case 0xC8: return SDL_SCANCODE_UP;
    case 0xC9: return SDL_SCANCODE_PAGEUP;
    case 0xCB: return SDL_SCANCODE_LEFT;
    case 0xCD: return SDL_SCANCODE_RIGHT;
    case 0xCF: return SDL_SCANCODE_END;
    case 0xD0: return SDL_SCANCODE_DOWN;
    case 0xD1: return SDL_SCANCODE_PAGEDOWN;
    case 0xD2: return SDL_SCANCODE_INSERT;
    case 0xD3: return SDL_SCANCODE_DELETE;
    case 0xDB: return SDL_SCANCODE_LGUI;
    case 0xDC: return SDL_SCANCODE_RGUI;
    case 0xDD: return SDL_SCANCODE_APPLICATION;
    default: return SDL_SCANCODE_UNKNOWN;
    }
}

static XBOOL VxKeyStateActive(unsigned char keystate[256], XDWORD key) {
    return keystate && key < 256 && (keystate[key] & 0x81) != 0;
}

char VxScanCodeToAscii(XDWORD scancode, unsigned char keystate[256]) {
    const XBOOL shift = VxKeyStateActive(keystate, 0x2A) || VxKeyStateActive(keystate, 0x36);
    const XBOOL caps = keystate && (keystate[0x3A] & 0x01) != 0;
    const XBOOL upper = shift != caps;

    switch (scancode) {
    case 0x02: return shift ? '!' : '1';
    case 0x03: return shift ? '@' : '2';
    case 0x04: return shift ? '#' : '3';
    case 0x05: return shift ? '$' : '4';
    case 0x06: return shift ? '%' : '5';
    case 0x07: return shift ? '^' : '6';
    case 0x08: return shift ? '&' : '7';
    case 0x09: return shift ? '*' : '8';
    case 0x0A: return shift ? '(' : '9';
    case 0x0B: return shift ? ')' : '0';
    case 0x0C: return shift ? '_' : '-';
    case 0x0D: return shift ? '+' : '=';
    case 0x10: return upper ? 'Q' : 'q';
    case 0x11: return upper ? 'W' : 'w';
    case 0x12: return upper ? 'E' : 'e';
    case 0x13: return upper ? 'R' : 'r';
    case 0x14: return upper ? 'T' : 't';
    case 0x15: return upper ? 'Y' : 'y';
    case 0x16: return upper ? 'U' : 'u';
    case 0x17: return upper ? 'I' : 'i';
    case 0x18: return upper ? 'O' : 'o';
    case 0x19: return upper ? 'P' : 'p';
    case 0x1A: return shift ? '{' : '[';
    case 0x1B: return shift ? '}' : ']';
    case 0x1E: return upper ? 'A' : 'a';
    case 0x1F: return upper ? 'S' : 's';
    case 0x20: return upper ? 'D' : 'd';
    case 0x21: return upper ? 'F' : 'f';
    case 0x22: return upper ? 'G' : 'g';
    case 0x23: return upper ? 'H' : 'h';
    case 0x24: return upper ? 'J' : 'j';
    case 0x25: return upper ? 'K' : 'k';
    case 0x26: return upper ? 'L' : 'l';
    case 0x27: return shift ? ':' : ';';
    case 0x28: return shift ? '"' : '\'';
    case 0x29: return shift ? '~' : '`';
    case 0x2B: return shift ? '|' : '\\';
    case 0x2C: return upper ? 'Z' : 'z';
    case 0x2D: return upper ? 'X' : 'x';
    case 0x2E: return upper ? 'C' : 'c';
    case 0x2F: return upper ? 'V' : 'v';
    case 0x30: return upper ? 'B' : 'b';
    case 0x31: return upper ? 'N' : 'n';
    case 0x32: return upper ? 'M' : 'm';
    case 0x33: return shift ? '<' : ',';
    case 0x34: return shift ? '>' : '.';
    case 0x35: return shift ? '?' : '/';
    case 0x39: return ' ';
    default: return '\0';
    }
}

XBOOL VxIsKeyDown(XDWORD scancode) {
    const SDL_Scancode key = VxScanCodeToSdlScancode(scancode);
    int count = 0;
    const bool *state = SDL_GetKeyboardState(&count);
    return state && key != SDL_SCANCODE_UNKNOWN && key < count && state[key];
}

int VxScanCodeToName(XDWORD scancode, char *keyName) {
    if (!keyName)
        return 0;

    const char ascii = VxScanCodeToAscii(scancode, nullptr);
    if (ascii >= 33 && ascii <= 126) {
        keyName[0] = (char)toupper((unsigned char)ascii);
        keyName[1] = '\0';
        return 2;
    }

    switch (scancode) {
    case 0x0E:
        strcpy(keyName, "Backspace");
        return 10;
    case 0x0F:
        strcpy(keyName, "Tab");
        return 4;
    case 0x1C:
        strcpy(keyName, "Enter");
        return 6;
    case 0x2A:
        strcpy(keyName, "Left Shift");
        return 11;
    case 0x36:
        strcpy(keyName, "Right Shift");
        return 12;
    case 0x1D:
        strcpy(keyName, "Left Ctrl");
        return 10;
    case 0x9D:
        strcpy(keyName, "Right Ctrl");
        return 11;
    case 0x38:
        strcpy(keyName, "Left Alt");
        return 9;
    case 0xB8:
        strcpy(keyName, "Right Alt");
        return 10;
    case 0x39:
        strcpy(keyName, "Space");
        return 6;
    case 0x01:
        strcpy(keyName, "Escape");
        return 7;
    case 0x3B:
        strcpy(keyName, "F1");
        return 3;
    case 0x3C:
        strcpy(keyName, "F2");
        return 3;
    case 0x3D:
        strcpy(keyName, "F3");
        return 3;
    case 0x3E:
        strcpy(keyName, "F4");
        return 3;
    case 0x3F:
        strcpy(keyName, "F5");
        return 3;
    case 0x40:
        strcpy(keyName, "F6");
        return 3;
    case 0x41:
        strcpy(keyName, "F7");
        return 3;
    case 0x42:
        strcpy(keyName, "F8");
        return 3;
    case 0x43:
        strcpy(keyName, "F9");
        return 3;
    case 0x44:
        strcpy(keyName, "F10");
        return 4;
    case 0x57:
        strcpy(keyName, "F11");
        return 4;
    case 0x58:
        strcpy(keyName, "F12");
        return 4;
    case 0x37:
        strcpy(keyName, "Numpad *");
        return 9;
    case 0x47:
        strcpy(keyName, "Numpad 7");
        return 9;
    case 0x48:
        strcpy(keyName, "Numpad 8");
        return 9;
    case 0x49:
        strcpy(keyName, "Numpad 9");
        return 9;
    case 0x4A:
        strcpy(keyName, "Numpad -");
        return 9;
    case 0x4B:
        strcpy(keyName, "Numpad 4");
        return 9;
    case 0x4C:
        strcpy(keyName, "Numpad 5");
        return 9;
    case 0x4D:
        strcpy(keyName, "Numpad 6");
        return 9;
    case 0x4E:
        strcpy(keyName, "Numpad +");
        return 9;
    case 0x4F:
        strcpy(keyName, "Numpad 1");
        return 9;
    case 0x50:
        strcpy(keyName, "Numpad 2");
        return 9;
    case 0x51:
        strcpy(keyName, "Numpad 3");
        return 9;
    case 0x52:
        strcpy(keyName, "Numpad 0");
        return 9;
    case 0x53:
        strcpy(keyName, "Numpad .");
        return 9;
    case 0x8D:
        strcpy(keyName, "Numpad =");
        return 9;
    case 0x9C:
        strcpy(keyName, "Numpad Enter");
        return 13;
    case 0xB3:
        strcpy(keyName, "Numpad ,");
        return 9;
    case 0xB5:
        strcpy(keyName, "Numpad /");
        return 9;
    case 0xC7:
        strcpy(keyName, "Home");
        return 5;
    case 0xCF:
        strcpy(keyName, "End");
        return 4;
    case 0xC9:
        strcpy(keyName, "PREVIOUS");
        return 9;
    case 0xD1:
        strcpy(keyName, "NEXT");
        return 5;
    case 0xD2:
        strcpy(keyName, "Insert");
        return 7;
    case 0xD3:
        strcpy(keyName, "Delete");
        return 7;
    case 0xCB:
        strcpy(keyName, "Left Arrow");
        return 11;
    case 0xCD:
        strcpy(keyName, "Right Arrow");
        return 12;
    case 0xC8:
        strcpy(keyName, "Up Arrow");
        return 9;
    case 0xD0:
        strcpy(keyName, "Down Arrow");
        return 11;
    default:
        break;
    }

    SDL_Scancode sc = VxScanCodeToSdlScancode(scancode);
    const char *name = SDL_GetScancodeName(sc);
    if (name && *name) {
        strcpy(keyName, name);
        return (int)strlen(name) + 1;
    }

    if (keyName)
        keyName[0] = '\0';
    return 1;
}

// ============================================================================
// Cursor Functions
// ============================================================================

int VxShowCursor(XBOOL show) {
    static int s_cursorDisplayCount = 0;

    if (show)
        ++s_cursorDisplayCount;
    else
        --s_cursorDisplayCount;

    if (s_cursorDisplayCount >= 0) {
        SDL_ShowCursor();
    } else {
        SDL_HideCursor();
    }

    return s_cursorDisplayCount;
}

XBOOL VxSetCursor(VXCURSOR_POINTER cursorID) {
    SDL_SystemCursor sdlCursor;
    
    switch (cursorID) {
    case VXCURSOR_NORMALSELECT:
        sdlCursor = SDL_SYSTEM_CURSOR_DEFAULT;
        break;
    case VXCURSOR_BUSY:
        sdlCursor = SDL_SYSTEM_CURSOR_WAIT;
        break;
    case VXCURSOR_MOVE:
        sdlCursor = SDL_SYSTEM_CURSOR_MOVE;
        break;
    case VXCURSOR_LINKSELECT:
        sdlCursor = SDL_SYSTEM_CURSOR_POINTER;
        break;
    default:
        return TRUE;
    }

    // Cursor selection is harmless before the video subsystem exists. Treat it
    // as a successful no-op so headless tools and tests retain the legacy API
    // behavior without forcing video initialization.
    if (!SDL_WasInit(SDL_INIT_VIDEO))
        return TRUE;
    
    SDL_Cursor *cursor = SDL_CreateSystemCursor(sdlCursor);
    if (cursor) {
        SDL_SetCursor(cursor);
        return TRUE;
    }
    return FALSE;
}

// ============================================================================
// Environment Variable Functions
// ============================================================================

static XBOOL VxGetNativePathEnvironment(const char *name, XArray<char> &path) {
#ifdef _WIN32
    XArray<wchar_t> wideName;
    if (!VxPathToWide(name, CP_UTF8, wideName))
        return FALSE;
    DWORD length = GetEnvironmentVariableW(wideName.Begin(), NULL, 0);
    if (!length || length > INT_MAX)
        return FALSE;
    XArray<wchar_t> value;
    value.Resize((int)length);
    DWORD written = GetEnvironmentVariableW(wideName.Begin(), value.Begin(), length);
    if (!written || written >= length)
        return FALSE;
    return VxPathFromWide(value.Begin(), CP_UTF8, path);
#else
    const char *value = getenv(name);
    if (!value || !*value || strlen(value) >= INT_MAX)
        return FALSE;
    path.Resize((int)strlen(value) + 1);
    memcpy(path.Begin(), value, path.Size());
    return TRUE;
#endif
}

void VxAddLibrarySearchPath(const char *path) {
    if (!path)
        return;
#ifdef _WIN32
    XArray<wchar_t> native;
    if (!VxPathToWide(path, GetACP(), native))
        return;
    DWORD previous = GetEnvironmentVariableW(L"PATH", NULL, 0);
    size_t length = (size_t)native.Size() - 1;
    if (length + previous + 1 > XString::MAX_LENGTH) {
        SDL_SetError("Library search path exceeds the legacy string limit");
        return;
    }
    XArray<wchar_t> combined;
    combined.Resize((int)(length + previous + 1));
    memcpy(combined.Begin(), native.Begin(), native.Size() * sizeof(wchar_t));
    if (previous) {
        DWORD written = GetEnvironmentVariableW(L"PATH", combined.Begin() + length + 1, previous);
        if (!written || written >= previous) {
            SDL_SetError("Cannot read the library search path");
            return;
        }
        combined[(int)length] = L';';
    }
    SetEnvironmentVariableW(L"PATH", combined.Begin());
#else
    const char *name = "LD_LIBRARY_PATH";
    const char separator = ':';
    XArray<char> previous;
    if (strlen(path) > XString::MAX_LENGTH) {
        SDL_SetError("Library search path exceeds the legacy string limit");
        return;
    }
    XString combined = path;
    if (VxGetNativePathEnvironment(name, previous)) {
        if (strlen(path) + strlen(previous.Begin()) + 1 > XString::MAX_LENGTH) {
            SDL_SetError("Library search path exceeds the legacy string limit");
            return;
        }
        combined << separator << previous.Begin();
    }
    setenv(name, combined.CStr(), 1);
#endif
}

XBOOL VxGetEnvironmentVariable(const char *envName, XString &envValue) {
    if (!envName || !*envName) {
        envValue = "";
        return FALSE;
    }

#ifdef _WIN32
    SetLastError(ERROR_SUCCESS);
    DWORD required = GetEnvironmentVariableA(envName, NULL, 0);
    if (required == 0) {
        envValue = "";
        return GetLastError() != ERROR_ENVVAR_NOT_FOUND;
    }
    if (required - 1 > 0xFFFFu) {
        envValue = "";
        return FALSE;
    }

    char *buffer = new char[required];
    DWORD written = GetEnvironmentVariableA(envName, buffer, required);
    if (written == 0 || written >= required) {
        delete[] buffer;
        envValue = "";
        return FALSE;
    }
    envValue = buffer;
    delete[] buffer;
    return TRUE;
#else
    const char *value = getenv(envName);
    if (!value) {
        envValue = "";
        return FALSE;
    }
    envValue = value;
    return TRUE;
#endif
}

XBOOL VxSetEnvironmentVariable(const char *envName, const char *envValue) {
    if (!envName || !*envName)
        return FALSE;
#ifdef _WIN32
    return SetEnvironmentVariableA(envName, envValue);
#else
    if (envValue)
        return setenv(envName, envValue, 1) == 0;
    else
        return unsetenv(envName) == 0;
#endif
}

// ============================================================================
// Window Functions (minimal stubs - SDL windows are managed differently)
// ============================================================================

static SDL_Window *VxAsSDLWindow(WIN_HANDLE Win) {
    return (SDL_Window *)Win;
}

WIN_HANDLE VxWindowFromPoint(CKPOINT pt) {
    (void)pt;
    // SDL doesn't provide this functionality
    return NULL;
}

XBOOL VxGetClientRect(WIN_HANDLE Win, CKRECT *rect) {
    if (!rect)
        return FALSE;

    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        int w, h;
        if (SDL_GetWindowSize(window, &w, &h)) {
            rect->left = 0;
            rect->top = 0;
            rect->right = w;
            rect->bottom = h;
            return TRUE;
        }
    }
    
    memset(rect, 0, sizeof(CKRECT));
    return FALSE;
}

XBOOL VxGetWindowRect(WIN_HANDLE Win, CKRECT *rect) {
    if (!rect)
        return FALSE;

    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        int x, y, w, h;
        if (SDL_GetWindowPosition(window, &x, &y) && SDL_GetWindowSize(window, &w, &h)) {
            rect->left = x;
            rect->top = y;
            rect->right = x + w;
            rect->bottom = y + h;
            return TRUE;
        }
    }
    
    memset(rect, 0, sizeof(CKRECT));
    return FALSE;
}

XBOOL VxScreenToClient(WIN_HANDLE Win, CKPOINT *pt) {
    if (!pt)
        return FALSE;

    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        int wx, wy;
        if (SDL_GetWindowPosition(window, &wx, &wy)) {
            pt->x -= wx;
            pt->y -= wy;
            return TRUE;
        }
    }
    return FALSE;
}

XBOOL VxClientToScreen(WIN_HANDLE Win, CKPOINT *pt) {
    if (!pt)
        return FALSE;

    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        int wx, wy;
        if (SDL_GetWindowPosition(window, &wx, &wy)) {
            pt->x += wx;
            pt->y += wy;
            return TRUE;
        }
    }
    return FALSE;
}

WIN_HANDLE VxSetParent(WIN_HANDLE Child, WIN_HANDLE Parent) {
    SDL_Window *child = VxAsSDLWindow(Child);
    SDL_Window *parent = VxAsSDLWindow(Parent);
    
    if (child) {
        if (SDL_SetWindowParent(child, parent)) {
            return Parent;
        }
    }
    return NULL;
}

WIN_HANDLE VxGetParent(WIN_HANDLE Win) {
    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        return (WIN_HANDLE)SDL_GetWindowParent(window);
    }
    return NULL;
}

XBOOL VxMoveWindow(WIN_HANDLE Win, int x, int y, int Width, int Height, XBOOL Repaint) {
    (void)Repaint;
    
    SDL_Window *window = VxAsSDLWindow(Win);
    if (window) {
        SDL_SetWindowPosition(window, x, y);
        SDL_SetWindowSize(window, Width, Height);
        return TRUE;
    }
    return FALSE;
}

// ============================================================================
// Directory and Path Functions
// ============================================================================

XString VxGetTempPath() {
#if defined(__ANDROID__)
    if (SDL_GetAndroidJNIEnv()) {
        const char *cache = SDL_GetAndroidCachePath();
        return cache ? cache : "";
    }
#endif
#if defined(_WIN32)
    DWORD length = GetTempPathA(0, NULL);
    if (!length || length >= INT_MAX)
        return "";
    XArray<char> path;
    path.Resize((int)length);
    DWORD written = GetTempPathA(length, path.Begin());
    return written && written < length ? XString(path.Begin()) : XString("");
#else
    const char *path = getenv("TMPDIR");
    if (!path || !*path) path = getenv("TMP");
    if (!path || !*path) path = getenv("TEMP");
    return path && *path ? path : "/tmp/";
#endif
}

XBOOL VxMakeDirectory(const char *path) {
#ifdef _WIN32
    XArray<char> native;
    if (!VxPathToUtf8(path, native))
        return FALSE;
    path = native.Begin();
#endif
    return SDL_CreateDirectory(path);
}

XBOOL VxRemoveDirectory(const char *path) {
    // SDL3 doesn't have a direct rmdir, use platform-specific calls
#ifdef _WIN32
    return RemoveDirectoryA(path);
#else
    return rmdir(path) == 0;
#endif
}

static XBOOL VxRemoveTreeEntry(const char *path, XBOOL root);

static SDL_EnumerationResult SDLCALL VxRemoveDirectoryEntry(void *, const char *dir, const char *name) {
    // SDL supplies a UTF-8 directory with a trailing separator.
    XString child = dir;
    child << name;
    if (child.Length() != strlen(dir) + strlen(name))
        return SDL_ENUM_FAILURE;
    return VxRemoveTreeEntry(child.CStr(), FALSE) ? SDL_ENUM_CONTINUE : SDL_ENUM_FAILURE;
}

static XBOOL VxRemoveTreeEntry(const char *path, XBOOL root) {
    // Files, links and empty subdirectories need no enumeration.
    if (!root && SDL_RemovePath(path))
        return TRUE;

    // SDL_GetPathInfo follows links. Only descend into real directories.
#ifdef _WIN32
    XArray<wchar_t> wide;
    if (!VxPathToWide(path, CP_UTF8, wide))
        return FALSE;
    DWORD attributes = GetFileAttributesW(wide.Begin());
    if (attributes == INVALID_FILE_ATTRIBUTES || (attributes & FILE_ATTRIBUTE_REPARSE_POINT))
        return FALSE;
    const bool directory = (attributes & FILE_ATTRIBUTE_DIRECTORY) != 0;
    if (!directory && !root && (attributes & FILE_ATTRIBUTE_READONLY)) {
        if (!SetFileAttributesW(wide.Begin(), attributes & ~FILE_ATTRIBUTE_READONLY))
            return FALSE;
        if (SDL_RemovePath(path))
            return TRUE;
        SetFileAttributesW(wide.Begin(), attributes);
        return FALSE;
    }
#else
    struct stat info;
    const bool directory = lstat(path, &info) == 0 && S_ISDIR(info.st_mode);
#endif
    if (!directory)
        return FALSE;
    // Avoid enumeration for empty temporary directories.
    if (root && SDL_RemovePath(path))
        return TRUE;
    return SDL_EnumerateDirectory(path, VxRemoveDirectoryEntry, NULL) && SDL_RemovePath(path);
}

#ifdef _WIN32
static XBOOL VxDirectoryTreePath(const char *path, XString &directory) {
    XArray<wchar_t> wide;
    if (!VxPathToWide(path, GetACP(), wide))
        return FALSE;
    wchar_t *end = wide.Begin() + wide.Size() - 1;
    while (end > wide.Begin() && (end[-1] == L'/' || end[-1] == L'\\'))
        *--end = 0;
    if (end == wide.Begin() || wcschr(L":. ", end[-1]))
        return FALSE;

    // Resolve relative components before adding the extended prefix. Even
    // a short directory can contain entries beyond MAX_PATH.
    DWORD size = GetFullPathNameW(wide.Begin(), 0, NULL, NULL);
    if (!size || size > 32768)
        return FALSE;
    XArray<wchar_t> full;
    full.Resize((int)size);
    DWORD length = GetFullPathNameW(wide.Begin(), size, full.Begin(), NULL);
    if (!length || length >= size)
        return FALSE;

    const wchar_t *name = full.Begin();
    if (!wcsncmp(name, L"\\\\.\\", 4))
        return FALSE;
    if (!wcsncmp(name, L"\\\\?\\", 4))
        name += 4;
    if (wcspbrk(name, L"*?") || full[(int)length - 1] == L'\\')
        return FALSE;

    // Restrict recursion to directories below a drive or share root.
    if (!wcsncmp(name, L"\\\\", 2) || !_wcsnicmp(name, L"UNC\\", 4)) {
        name += *name == L'\\' ? 2 : 4;
        const wchar_t *share = wcschr(name, L'\\');
        if (!share || share == name || share[1] == L'\\' || !wcschr(share + 1, L'\\'))
            return FALSE;
        directory = "\\\\?\\UNC\\";
    } else {
        if (!iswalpha(name[0]) || name[1] != L':' || name[2] != L'\\')
            return FALSE;
        directory = "\\\\?\\";
    }
    XArray<char> utf8;
    if (!VxPathFromWide(name, CP_UTF8, utf8) || utf8.Size() - 1 > XString::MAX_LENGTH - directory.Length())
        return FALSE;
    directory << utf8.Begin();
    return TRUE;
}
#else
static XBOOL VxDirectoryTreePath(const char *path, XString &directory) {
    // lstat follows the final link when the path ends in a slash.
    size_t length = strlen(path);
    while (length && path[length - 1] == '/')
        --length;
    if (!length)
        return FALSE;
#if defined(SDL_PLATFORM_ANDROID) || defined(SDL_PLATFORM_IOS)
    // Use the same storage root as SDL_EnumerateDirectory and SDL_RemovePath.
    if (*path != '/') {
#ifdef SDL_PLATFORM_ANDROID
        if (!SDL_GetAndroidJNIEnv()) return FALSE;
        const char *base = SDL_GetAndroidInternalStoragePath();
        if (!base || !*base)
            return FALSE;
        directory << base << '/';
#else
        char *base = SDL_GetPrefPath("", "");
        if (!base)
            return FALSE;
        directory = base;
        SDL_free(base);
#endif
    }
#endif
    if (length > XString::MAX_LENGTH - directory.Length())
        return FALSE;
    directory << XString(path, (int)length);
    const char *leaf = strrchr(directory.CStr(), '/');
    leaf = leaf ? leaf + 1 : directory.CStr();
    return strcmp(leaf, ".") && strcmp(leaf, "..");
}
#endif

XBOOL VxDeleteDirectory(const char *path) {
    XString directory;
    return path && *path && VxDirectoryTreePath(path, directory) && VxRemoveTreeEntry(directory.CStr(), TRUE);
}

XBOOL VxFileExists(const char *path) {
    if (!path)
        return FALSE;
#ifdef _WIN32
    XArray<char> native;
    if (!VxPathToUtf8(path, native))
        return FALSE;
    path = native.Begin();
#endif
    SDL_PathInfo info;
    return SDL_GetPathInfo(path, &info) && info.type == SDL_PATHTYPE_FILE;
}

XBOOL VxDirectoryExists(const char *path) {
    if (!path)
        return FALSE;
#ifdef _WIN32
    XArray<char> native;
    if (!VxPathToUtf8(path, native))
        return FALSE;
    path = native.Begin();
#endif
    SDL_PathInfo info;
    return SDL_GetPathInfo(path, &info) && info.type == SDL_PATHTYPE_DIRECTORY;
}

XBOOL VxCopyFile(const char *src, const char *dst, XBOOL failIfExists) {
    if (!src || !dst)
        return FALSE;
    if (failIfExists && VxFileExists(dst))
        return FALSE;

    FILE *input = fopen(src, "rb");
    if (!input)
        return FALSE;
    FILE *output = fopen(dst, "wb");
    if (!output) {
        fclose(input);
        return FALSE;
    }

    char buffer[64 * 1024];
    size_t read = 0;
    XBOOL ok = TRUE;
    while ((read = fread(buffer, 1, sizeof(buffer), input)) > 0) {
        if (fwrite(buffer, 1, read, output) != read) {
            ok = FALSE;
            break;
        }
    }
    if (ferror(input))
        ok = FALSE;
    if (fclose(output) != 0)
        ok = FALSE;
    if (fclose(input) != 0)
        ok = FALSE;
    return ok;
}

XBOOL VxDeleteFile(const char *path) {
    if (!path)
        return FALSE;
#ifdef _WIN32
    return DeleteFileA(path);
#else
    return unlink(path) == 0;
#endif
}

static XBOOL VxDirectoryNameMatches(const char *name, const char *mask) {
    if (!mask || !*mask)
        return TRUE;
#ifdef _WIN32
    const char *n = name;
    const char *m = mask;
    const char *star = NULL;
    const char *retry = NULL;
    while (*n) {
        if (*m == '?' || tolower((unsigned char)*m) == tolower((unsigned char)*n)) {
            ++m;
            ++n;
        } else if (*m == '*') {
            star = m++;
            retry = n;
        } else if (star) {
            m = star + 1;
            n = ++retry;
        } else {
            return FALSE;
        }
    }
    while (*m == '*')
        ++m;
    return *m == '\0';
#else
    return fnmatch(mask, name, 0) == 0;
#endif
}

static XString VxJoinPathString(const char *dir, const char *file) {
    XString result = dir ? dir : "";
#ifdef _WIN32
    if (result.Length() > 0 && !VxPathEndsWithSeparator(result.CStr())) {
#else
    // This helper joins native UTF-8 entries returned by opendir.
    if (result.Length() > 0 && result.Back() != '/') {
#endif
#ifdef _WIN32
        result << '\\';
#else
        result << '/';
#endif
    }
    result << (file ? file : "");
    return result;
}

#ifndef _WIN32
static XBOOL VxStatDirectoryEntry(const char *dir, const char *name, XBOOL &isDirectory, size_t &size) {
    XString fullpath = VxJoinPathString(dir, name);
    struct stat st;
    if (stat(fullpath.CStr(), &st) != 0)
        return FALSE;
    isDirectory = S_ISDIR(st.st_mode) ? TRUE : FALSE;
    size = (size_t)st.st_size;
    return TRUE;
}

#if defined(DT_DIR)
static XBOOL VxGetDirectoryEntryInfo(const char *dir, const char *name, unsigned char type, XBOOL &isDirectory, size_t &size) {
    if (type == DT_DIR) {
        isDirectory = TRUE;
        size = 0;
        return TRUE;
    }
    if (type == DT_REG) {
        return VxStatDirectoryEntry(dir, name, isDirectory, size);
    }

    if (type != DT_UNKNOWN
#if defined(DT_LNK)
        && type != DT_LNK
#endif
    ) {
        isDirectory = FALSE;
        size = 0;
        return TRUE;
    }

    return VxStatDirectoryEntry(dir, name, isDirectory, size);
}
#endif
#endif

XBOOL VxListDirectory(const char *dir, const char *mask, XBOOL includeDirectories, VxDirectoryEntryCallback callback, void *userData) {
    if (!dir || !callback)
        return FALSE;
#ifdef _WIN32
    XString search = VxJoinPathString(dir, (mask && *mask) ? mask : "*");
    WIN32_FIND_DATAA findData;
    HANDLE hFind = FindFirstFileA(search.CStr(), &findData);
    if (hFind == INVALID_HANDLE_VALUE)
        return FALSE;
    XBOOL ok = TRUE;
    do {
        if (strcmp(findData.cFileName, ".") == 0 || strcmp(findData.cFileName, "..") == 0)
            continue;
        XBOOL isDirectory = (findData.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0;
        if (isDirectory && !includeDirectories)
            continue;
        VxDirectoryEntry entry;
        entry.Name = findData.cFileName;
        entry.IsDirectory = isDirectory;
        entry.Size = (size_t)(((uint64_t)findData.nFileSizeHigh << 32) | findData.nFileSizeLow);
        if (!callback(&entry, userData)) {
            ok = FALSE;
            break;
        }
    } while (FindNextFileA(hFind, &findData));
    DWORD error = GetLastError();
    FindClose(hFind);
    return ok && error == ERROR_NO_MORE_FILES;
#else
    DIR *handle = opendir(dir);
    if (!handle)
        return FALSE;
    XBOOL ok = TRUE;
    struct dirent *entryData;
    while ((entryData = readdir(handle)) != NULL) {
        if (strcmp(entryData->d_name, ".") == 0 || strcmp(entryData->d_name, "..") == 0)
            continue;
        if (!VxDirectoryNameMatches(entryData->d_name, mask))
            continue;

        XBOOL isDirectory = FALSE;
        size_t size = 0;
#if defined(DT_DIR)
        if (!VxGetDirectoryEntryInfo(dir, entryData->d_name, entryData->d_type, isDirectory, size))
            continue;
#else
        if (!VxStatDirectoryEntry(dir, entryData->d_name, isDirectory, size))
            continue;
#endif
        if (isDirectory && !includeDirectories)
            continue;

        VxDirectoryEntry entry;
        entry.Name = entryData->d_name;
        entry.IsDirectory = isDirectory;
        entry.Size = size;
        if (!callback(&entry, userData)) {
            ok = FALSE;
            break;
        }
    }
    closedir(handle);
    return ok;
#endif
}

XBOOL VxGetCurrentDirectory(char *path, size_t pathSize) {
    if (!path || pathSize == 0)
        return FALSE;
#ifdef _WIN32
    DWORD result = GetCurrentDirectoryA((DWORD) pathSize, path);
    return result != 0 && result < pathSize;
#else
    return getcwd(path, pathSize) != NULL;
#endif
}

XString VxGetCurrentDirectory() {
#ifdef _WIN32
    DWORD required = GetCurrentDirectoryA(0, NULL);
    if (required == 0)
        return "";

    char *buffer = new char[required];
    DWORD written = GetCurrentDirectoryA(required, buffer);
    if (written == 0 || written >= required) {
        delete[] buffer;
        return "";
    }

    XString path(buffer, (int) written);
    delete[] buffer;
    return path;
#else
    char *buffer = getcwd(NULL, 0);
    if (!buffer)
        return "";
    XString path(buffer);
    free(buffer);
    return path;
#endif
}

XBOOL VxGetApplicationBasePath(char *path, size_t pathSize) {
    if (!path || pathSize == 0)
        return FALSE;
#ifdef __ANDROID__
    if (!SDL_GetAndroidJNIEnv()) {
        char file[PATH_MAX];
        if (!realpath("/proc/self/exe", file)) return FALSE;
        const char *slash = strrchr(file, '/');
        if (!slash) return FALSE;
        const size_t length = slash - file + 1;
        if (length >= pathSize) return FALSE;
        memcpy(path, file, length);
        path[length] = 0;
        return TRUE;
    }
#endif
    const char *basePath = SDL_GetBasePath();
#ifdef _WIN32
    XArray<char> ansi;
    if (!VxPathFromUtf8(basePath, ansi))
        return FALSE;
    basePath = ansi.Begin();
#endif
    if (!basePath || strlen(basePath) + 1 > pathSize)
        return FALSE;
    memcpy(path, basePath, strlen(basePath) + 1);
    return TRUE;
}

XBOOL VxGetUserConfigPath(const char *appName, char *path, size_t pathSize) {
    if (!path || pathSize == 0)
        return FALSE;
    XString configPath;
    if (!VxGetUserConfigPath(appName, configPath))
        return FALSE;
    const size_t configPathLength = strlen(configPath.CStr());
    if (configPathLength + 1 > pathSize) {
        path[0] = '\0';
        return FALSE;
    }
    memcpy(path, configPath.CStr(), configPathLength + 1);
    return TRUE;
}

static XBOOL VxMakeNativeConfigPath(const XArray<char> &base, const char *prefix,
                                  const char *name, XString &path) {
    size_t length = strlen(base.Begin());
    XBOOL separator = length && base[length - 1] != '/' && base[length - 1] != '\\';
    if (length + (separator ? 1 : 0) + strlen(prefix) + strlen(name) + 1 > XString::MAX_LENGTH)
        return SDL_SetError("Configuration path exceeds the legacy string limit");
    path = base.Begin();
    if (separator) path << '/';
    path << prefix << name << '/';
    return TRUE;
}

XBOOL VxGetUserConfigPath(const char *appName, XString &path) {
    path = "";
    const char *name = (appName && *appName) ? appName : VxUserConfigApplicationName();
    XArray<char> base;
#ifdef _WIN32
    XArray<char> nativeName;
    if (!VxPathToUtf8(name, nativeName))
        return FALSE;
    name = nativeName.Begin();
#endif
    XString native;
    if (VxGetNativePathEnvironment(VxUserConfigHomeEnvironmentVariable(), base)) {
        if (!VxMakeNativeConfigPath(base, "", name, native))
            return FALSE;
    } else {
#ifdef __ANDROID__
        char *prefPath = SDL_GetAndroidJNIEnv() ? SDL_GetPrefPath("", name) : NULL;
#else
        char *prefPath = SDL_GetPrefPath("", name);
#endif
        if (prefPath) {
            if (strlen(prefPath) > XString::MAX_LENGTH) {
                SDL_free(prefPath);
                return FALSE;
            }
            native = prefPath;
            SDL_free(prefPath);
        } else {
#ifdef _WIN32
            if (!VxGetNativePathEnvironment("APPDATA", base) && !VxGetNativePathEnvironment("USERPROFILE", base))
                return FALSE;
            const char *prefix = "";
#elif defined(__APPLE__)
            if (!VxGetNativePathEnvironment("HOME", base)) return FALSE;
            const char *prefix = "Library/Application Support/";
#else
            const char *prefix = "";
            if (!VxGetNativePathEnvironment("XDG_CONFIG_HOME", base)) {
                if (!VxGetNativePathEnvironment("HOME", base)) return FALSE;
                prefix = ".config/";
            }
#endif
            if (!VxMakeNativeConfigPath(base, prefix, name, native))
                return FALSE;
        }
    }
#ifdef _WIN32
    XArray<char> ansi;
    if (!VxPathFromUtf8(native.CStr(), ansi) || !VxAssignPath(ansi, path))
        return FALSE;
#else
    path = native;
#endif
    XString marker;
    return VxMakePath(marker, path.CStr(), "_marker_") && VxCreateFileTree(marker.CStr());
}

XBOOL VxSetCurrentDirectory(const char *path) {
    // SDL3 doesn't provide this, use platform-specific
    if (!path)
        return FALSE;
#ifdef _WIN32
    XArray<wchar_t> wide;
    return VxPathToWide(path, GetACP(), wide) && SetCurrentDirectoryW(wide.Begin());
#else
    size_t len = strlen(path);
    char *normalized = new char[len + 1];

    for (size_t i = 0; i <= len; ++i)
        normalized[i] = (path[i] == '\\') ? '/' : path[i];

    XBOOL result = chdir(normalized) == 0;
    delete[] normalized;
    return result;
#endif
}

XBOOL VxMakePath(char *fullpath, size_t fullpathSize, const char *path, const char *file) {
    if (!path || !file || !fullpath || fullpathSize == 0)
        return FALSE;

    size_t pathLen = strlen(path);
    size_t fileLen = strlen(file);

#ifdef _WIN32
    char separator = '\\';
#else
    char separator = '/';
#endif

    XBOOL needSeparator = pathLen > 0 && !VxPathEndsWithSeparator(path);
    if (pathLen > ((size_t) -1) - (needSeparator ? 1 : 0))
        return FALSE;
    size_t totalLen = pathLen + (needSeparator ? 1 : 0);
    if (fileLen > ((size_t) -1) - totalLen)
        return FALSE;
    totalLen += fileLen;
    if (totalLen + 1 > fullpathSize)
        return FALSE;

    size_t pos = 0;
    if (pathLen > 0) {
        memcpy(fullpath, path, pathLen);
        pos = pathLen;
    }
    if (needSeparator)
        fullpath[pos++] = separator;
    if (fileLen > 0)
        memcpy(fullpath + pos, file, fileLen);

    fullpath[totalLen] = '\0';
    return TRUE;
}

XBOOL VxMakePath(XString &fullpath, const char *path, const char *file) {
    fullpath = "";
    if (!path || !file)
        return FALSE;

    size_t pathLen = strlen(path);
    size_t fileLen = strlen(file);
    if (pathLen > ((size_t) -1) - fileLen)
        return FALSE;
    size_t contentSize = pathLen + fileLen;
    if (contentSize > ((size_t) -1) - 2)
        return FALSE;
    size_t bufferSize = contentSize + 2;
    if (bufferSize > (size_t)XString::MAX_LENGTH + 1)
        return FALSE;

    char *buffer = new char[bufferSize];
    XBOOL ok = VxMakePath(buffer, bufferSize, path, file);
    if (ok)
        fullpath = buffer;
    delete[] buffer;
    return ok;
}

XBOOL VxTestDiskSpace(const char *dir, size_t size) {
    // SDL3 doesn't provide disk space info, use platform-specific
#ifdef _WIN32
    ULARGE_INTEGER freeBytesAvailable;
    if (GetDiskFreeSpaceExA(dir, &freeBytesAvailable, NULL, NULL)) {
        return size <= freeBytesAvailable.QuadPart;
    }
    return FALSE;
#else
    struct statvfs st;
    if (statvfs(dir, &st) != 0)
        return FALSE;
    unsigned long long freeBytes = (unsigned long long)st.f_bavail * st.f_frsize;
    return size <= freeBytes;
#endif
}

// ============================================================================
// Module Functions
// ============================================================================

XString VxGetModuleFileName(INSTANCE_HANDLE Handle) {
#ifdef _WIN32
    DWORD bufferSize = 260;
    for (;;) {
        char *buffer = new char[bufferSize];
        DWORD written = GetModuleFileNameA((HMODULE) Handle, buffer, bufferSize);
        if (written == 0) {
            delete[] buffer;
            return "";
        }
        if (written < bufferSize) {
            XString path(buffer, (int) written);
            delete[] buffer;
            return path;
        }
        delete[] buffer;
        if (bufferSize > ((DWORD) -1) / 2) {
            return "";
        }
        bufferSize = bufferSize + bufferSize;
    }
#else
    if (Handle == NULL) {
        // Get current executable path
#ifdef __ANDROID__
        char path[PATH_MAX];
        if (!SDL_GetAndroidJNIEnv())
            return realpath("/proc/self/exe", path) ? path : "";
#endif
        const char *basePath = SDL_GetBasePath();
        return basePath ? basePath : "";
    }

    Dl_info info;
    if (dladdr(Handle, &info) && info.dli_fname) {
        return info.dli_fname;
    }
#ifdef __ANDROID__
    if (!SDL_GetAndroidJNIEnv()) return "";
#endif
    const char *basePath = SDL_GetBasePath();
    return basePath ? basePath : "";
#endif
}

size_t VxGetModuleFileName(INSTANCE_HANDLE Handle, char *string, size_t StringSize) {
    if (!string || StringSize == 0)
        return 0;

    XString path = VxGetModuleFileName(Handle);
    const size_t pathLength = strlen(path.CStr());
    const size_t copyLength = (pathLength < StringSize - 1) ? pathLength : StringSize - 1;
    if (copyLength > 0)
        memcpy(string, path.CStr(), copyLength);
    string[copyLength] = '\0';
    return copyLength;
}

INSTANCE_HANDLE VxGetModuleHandle(const char *filename) {
#ifdef _WIN32
    return GetModuleHandleA(filename);
#else
    if (filename == NULL)
        return dlopen(NULL, RTLD_NOW);
    return dlopen(filename, RTLD_NOW | RTLD_NOLOAD);
#endif
}

#ifdef _WIN32
static bool IsFileTreeSeparator(char value) { return value == '\\' || value == '/'; }
static int SkipFileTreeUncRoot(const XString &filepath, int componentStart) {
    int pos = componentStart;
    for (int component = 0; component < 2; ++component) {
        while (pos < filepath.Length() && !IsFileTreeSeparator(filepath[pos])) ++pos;
        if (pos >= filepath.Length()) return static_cast<int>(filepath.Length());
        ++pos;
    }
    return pos;
}
#endif

XBOOL VxCreateFileTree(const char *file) {
    if (!file || file[0] == '\0')
        return FALSE;

#ifdef _WIN32
    XArray<char> native;
    if (!VxPathToUtf8(file, native))
        return FALSE;
    XString filepath;
    if (!VxAssignPath(native, filepath))
        return FALSE;
#else
    XString filepath = file;
    for (char *p = filepath.Str(); *p; ++p)
        if (*p == '\\') *p = '/';
#endif
    if (filepath.Length() <= 1)
        return FALSE;

#ifdef _WIN32
    char separator = '\\';
    int startPos = 0;


    if (filepath.Length() >= 8 && strncmp(filepath.CStr(), "\\\\?\\", 4) == 0 &&
        (filepath[4] == 'U' || filepath[4] == 'u') &&
        (filepath[5] == 'N' || filepath[5] == 'n') &&
        (filepath[6] == 'C' || filepath[6] == 'c') && IsFileTreeSeparator(filepath[7])) {
        startPos = SkipFileTreeUncRoot(filepath, 8); // Skip \\?\UNC\server\share\.
    } else if (filepath.Length() >= 7 && strncmp(filepath.CStr(), "\\\\?\\", 4) == 0 &&
        isalpha((unsigned char)filepath[4]) && filepath[5] == ':' &&
        IsFileTreeSeparator(filepath[6])) {
        startPos = 7; // Skip the extended-length drive prefix (\\?\C:\).
    } else if (filepath.Length() >= 3 && isalpha((unsigned char)filepath[0]) &&
               filepath[1] == ':' && IsFileTreeSeparator(filepath[2])) {
        startPos = 3; // Skip a normal drive root (C:\).
    } else if (filepath.Length() >= 2 && IsFileTreeSeparator(filepath[0]) && IsFileTreeSeparator(filepath[1])) {
        startPos = SkipFileTreeUncRoot(filepath, 2); // Skip \\server\share\.
    } else if (IsFileTreeSeparator(filepath[0])) {
        startPos = 1; // Root-relative path (\directory\file).
    }
#else
    char separator = '/';
    int startPos = 1;
#endif

    for (char *pch = &filepath[startPos]; *pch != '\0'; ++pch) {
        if (*pch != separator && *pch != '/')
            continue;
        *pch = '\0';
        
        // Check if directory exists, create if not
        SDL_PathInfo info;
        if (SDL_GetPathInfo(filepath.CStr(), &info)) {
            if (info.type != SDL_PATHTYPE_DIRECTORY) {
                *pch = separator;
                return FALSE;
            }
        } else if (!SDL_CreateDirectory(filepath.CStr())) {
            *pch = separator;
            return FALSE;
        }
        
        *pch = separator;
    }
    return TRUE;
}

XDWORD VxURLDownloadToCacheFile(const char *File, char *CachedFile, int szCachedFile) {
    // SDL3 doesn't provide URL downloading
    // This would require platform-specific code or a library like libcurl
    (void)File;
    if (CachedFile && szCachedFile > 0)
        CachedFile[0] = '\0';
    return 1; // Return error
}

// ============================================================================
// Bitmap Functions
// ============================================================================

BITMAP_HANDLE VxCreateBitmap(const VxImageDescEx &desc) {
#ifdef _WIN32
    if (desc.Width <= 0 || desc.Height <= 0)
        return NULL;

    BITMAPINFO bmi;
    memset(&bmi, 0, sizeof(bmi));
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = desc.Width;
    bmi.bmiHeader.biHeight = desc.Height;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 24;
    bmi.bmiHeader.biCompression = BI_RGB;

    void *bitmapBits = NULL;
    HBITMAP bitmap = CreateDIBSection(NULL, &bmi, DIB_RGB_COLORS, &bitmapBits, NULL, 0);
    if (!bitmap || !bitmapBits) {
        if (bitmap)
            DeleteObject(bitmap);
        return NULL;
    }

    DIBSECTION dibSection;
    if (!GetObjectA(bitmap, sizeof(dibSection), &dibSection)) {
        DeleteObject(bitmap);
        return NULL;
    }

    VxImageDescEx dstDesc;
    dstDesc.Width = desc.Width;
    dstDesc.Height = desc.Height;
    dstDesc.BytesPerLine = dibSection.dsBm.bmWidthBytes;
    dstDesc.BitsPerPixel = 24;
    dstDesc.RedMask = R_MASK;
    dstDesc.GreenMask = G_MASK;
    dstDesc.BlueMask = B_MASK;
    dstDesc.AlphaMask = 0;
    dstDesc.Image = static_cast<XBYTE *>(bitmapBits);
    if (desc.Image)
        VxDoBlitUpsideDown(desc, dstDesc);
    return bitmap;
#else
    if (desc.Width <= 0 || desc.Height <= 0) return NULL;
    SDL_Surface *surface = SDL_CreateSurface(desc.Width, desc.Height, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) return NULL;
    if (desc.Image) {
        VxImageDescEx target;
        target.Width = surface->w;
        target.Height = surface->h;
        target.BitsPerPixel = 32;
        target.BytesPerLine = surface->pitch;
        target.RedMask = R_MASK; target.GreenMask = G_MASK;
        target.BlueMask = B_MASK; target.AlphaMask = A_MASK;
        target.Image = static_cast<XBYTE *>(surface->pixels);
        VxDoBlit(desc, target);
    }
    return (BITMAP_HANDLE)surface;
#endif
}

void VxDeleteBitmap(BITMAP_HANDLE Bitmap) {
#ifdef _WIN32
    if (Bitmap)
        DeleteObject(Bitmap);
#else
    SDL_Surface *surface = (SDL_Surface *)Bitmap;
    if (surface) {
        SDL_DestroySurface(surface);
    }
#endif
}

XBYTE *VxConvertBitmap(BITMAP_HANDLE Bitmap, VxImageDescEx &desc) {
#ifdef _WIN32
    BITMAP_HANDLE bitmap24 = VxConvertBitmapTo24(Bitmap);
    if (!bitmap24)
        return NULL;

    DIBSECTION dibSection;
    if (!GetObjectA(bitmap24, sizeof(dibSection), &dibSection) || !dibSection.dsBm.bmBits) {
        if (bitmap24 != Bitmap)
            DeleteObject(bitmap24);
        return NULL;
    }

    VxImageDescEx srcDesc;
    srcDesc.Width = dibSection.dsBm.bmWidth;
    srcDesc.Height = dibSection.dsBm.bmHeight;
    srcDesc.BytesPerLine = dibSection.dsBm.bmWidthBytes;
    srcDesc.BitsPerPixel = dibSection.dsBm.bmBitsPixel;
    srcDesc.RedMask = R_MASK;
    srcDesc.GreenMask = G_MASK;
    srcDesc.BlueMask = B_MASK;
    srcDesc.AlphaMask = 0;
    srcDesc.Image = static_cast<XBYTE *>(dibSection.dsBm.bmBits);

    VxImageDescEx dstDesc = srcDesc;
    dstDesc.BytesPerLine = 4 * srcDesc.Width;
    dstDesc.BitsPerPixel = 32;
    dstDesc.AlphaMask = A_MASK;
    XBYTE *newImage;
    try {
        newImage = new XBYTE[(size_t)dstDesc.BytesPerLine * (size_t)dstDesc.Height];
    } catch (...) {
        if (bitmap24 != Bitmap)
            DeleteObject(bitmap24);
        throw;
    }
    dstDesc.Image = newImage;
    VxDoBlitUpsideDown(srcDesc, dstDesc);

    if (bitmap24 != Bitmap)
        DeleteObject(bitmap24);
    desc = dstDesc;
    return newImage;
#else
    SDL_Surface *surface = (SDL_Surface *)Bitmap;
    if (!surface)
        return NULL;
    
    SDL_Surface *converted = SDL_ConvertSurface(surface, SDL_PIXELFORMAT_ARGB8888);
    if (!converted) return NULL;
    desc = VxImageDescEx();
    desc.Width = converted->w;
    desc.Height = converted->h;
    desc.BitsPerPixel = 32;
    desc.BytesPerLine = converted->w * 4;
    desc.RedMask = R_MASK; desc.GreenMask = G_MASK;
    desc.BlueMask = B_MASK; desc.AlphaMask = A_MASK;
    try {
        desc.Image = new XBYTE[static_cast<size_t>(desc.BytesPerLine) * desc.Height];
    } catch (...) {
        SDL_DestroySurface(converted);
        throw;
    }
    for (int row = 0; row < desc.Height; ++row)
        memcpy(desc.Image + static_cast<size_t>(row) * desc.BytesPerLine,
               static_cast<XBYTE *>(converted->pixels) + static_cast<size_t>(row) * converted->pitch,
               desc.BytesPerLine);
    SDL_DestroySurface(converted);
    return desc.Image;
#endif
}

BITMAP_HANDLE VxConvertBitmapTo24(BITMAP_HANDLE Bitmap) {
#ifdef _WIN32
    if (!Bitmap)
        return NULL;

    BITMAP bm;
    if (!GetObjectA(Bitmap, sizeof(bm), &bm))
        return NULL;
    if (bm.bmBits && bm.bmBitsPixel == 24)
        return Bitmap;

    HDC srcDC = CreateCompatibleDC(NULL);
    if (!srcDC)
        return NULL;
    HGDIOBJ oldSrc = SelectObject(srcDC, Bitmap);

    BITMAPINFO bmi;
    memset(&bmi, 0, sizeof(bmi));
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = bm.bmWidth;
    bmi.bmiHeader.biHeight = bm.bmHeight;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 24;
    bmi.bmiHeader.biCompression = BI_RGB;

    void *bits = NULL;
    HBITMAP bitmap24 = CreateDIBSection(NULL, &bmi, DIB_RGB_COLORS, &bits, NULL, 0);
    HDC dstDC = bitmap24 ? CreateCompatibleDC(srcDC) : NULL;
    if (!bitmap24 || !bits || !dstDC) {
        SelectObject(srcDC, oldSrc);
        DeleteDC(srcDC);
        if (dstDC)
            DeleteDC(dstDC);
        if (bitmap24)
            DeleteObject(bitmap24);
        return NULL;
    }

    HGDIOBJ oldDst = SelectObject(dstDC, bitmap24);
    BitBlt(dstDC, 0, 0, bm.bmWidth, bm.bmHeight, srcDC, 0, 0, SRCCOPY);
    SelectObject(srcDC, oldSrc);
    SelectObject(dstDC, oldDst);
    DeleteDC(srcDC);
    DeleteDC(dstDC);
    return bitmap24;
#else
    SDL_Surface *surface = (SDL_Surface *)Bitmap;
    if (!surface)
        return NULL;
    
    SDL_Surface *converted = SDL_ConvertSurface(surface, SDL_PIXELFORMAT_RGB24);
    return (BITMAP_HANDLE)converted;
#endif
}

XBOOL VxCopyBitmap(BITMAP_HANDLE Bitmap, const VxImageDescEx &desc) {
#ifdef _WIN32
    if (!Bitmap || !desc.Image)
        return FALSE;

    BITMAP_HANDLE bitmap24 = VxConvertBitmapTo24(Bitmap);
    if (!bitmap24)
        return FALSE;

    DIBSECTION dibSection;
    if (!GetObjectA(bitmap24, sizeof(dibSection), &dibSection) || !dibSection.dsBm.bmBits) {
        if (bitmap24 != Bitmap)
            DeleteObject(bitmap24);
        return FALSE;
    }

    VxImageDescEx srcDesc;
    srcDesc.Width = dibSection.dsBm.bmWidth;
    srcDesc.Height = dibSection.dsBm.bmHeight;
    srcDesc.BytesPerLine = dibSection.dsBm.bmWidthBytes;
    srcDesc.BitsPerPixel = dibSection.dsBm.bmBitsPixel;
    srcDesc.RedMask = R_MASK;
    srcDesc.GreenMask = G_MASK;
    srcDesc.BlueMask = B_MASK;
    srcDesc.AlphaMask = 0;
    srcDesc.Image = static_cast<XBYTE *>(dibSection.dsBm.bmBits);
    VxDoBlitUpsideDown(srcDesc, desc);

    if (bitmap24 != Bitmap)
        DeleteObject(bitmap24);
    return TRUE;
#else
    SDL_Surface *surface = (SDL_Surface *)Bitmap;
    if (!surface || !desc.Image)
        return FALSE;
    
    if (!SDL_LockSurface(surface)) return FALSE;
    const SDL_PixelFormatDetails *format = SDL_GetPixelFormatDetails(surface->format);
    if (!format) { SDL_UnlockSurface(surface); return FALSE; }
    VxImageDescEx source;
    source.Width = surface->w; source.Height = surface->h;
    source.BitsPerPixel = format->bits_per_pixel; source.BytesPerLine = surface->pitch;
    source.RedMask = format->Rmask; source.GreenMask = format->Gmask;
    source.BlueMask = format->Bmask; source.AlphaMask = format->Amask;
    source.Image = static_cast<XBYTE *>(surface->pixels);
    VxDoBlit(source, desc);
    SDL_UnlockSurface(surface);
    return TRUE;
#endif
}

// ============================================================================
// OS Info
// ============================================================================

VX_OSINFO VxGetOs() {
    const char *platform = SDL_GetPlatform();
    
    if (strcmp(platform, "Windows") == 0)
        return VXOS_WINSEVEN;
    else if (strcmp(platform, "Mac OS X") == 0 || strcmp(platform, "macOS") == 0)
        return VXOS_MACOSX;
    else if (strcmp(platform, "Linux") == 0 || strcmp(platform, "Android") == 0)
        return VXOS_LINUXX86;
    
    return VXOS_UNKNOWN;
}

XBOOL VxGetMemoryStatus(VxMemoryStatus *status) {
    if (!status)
        return FALSE;
    memset(status, 0, sizeof(VxMemoryStatus));
#ifdef _WIN32
    MEMORYSTATUSEX statex;
    memset(&statex, 0, sizeof(statex));
    statex.dwLength = sizeof(statex);
    if (!GlobalMemoryStatusEx(&statex))
        return FALSE;
    status->MemoryLoad = statex.dwMemoryLoad;
    status->TotalPhysical = statex.ullTotalPhys;
    status->AvailablePhysical = statex.ullAvailPhys;
    status->TotalVirtual = statex.ullTotalVirtual;
    status->AvailableVirtual = statex.ullAvailVirtual;
    return TRUE;
#else
    long pageSize = sysconf(_SC_PAGESIZE);
    long physicalPages = sysconf(_SC_PHYS_PAGES);
    if (pageSize <= 0 || physicalPages <= 0)
        return FALSE;
    status->TotalPhysical = (uint64_t)pageSize * (uint64_t)physicalPages;
#if defined(_SC_AVPHYS_PAGES)
    long availablePages = sysconf(_SC_AVPHYS_PAGES);
    if (availablePages > 0)
        status->AvailablePhysical = (uint64_t)pageSize * (uint64_t)availablePages;
#endif
    status->TotalVirtual = status->TotalPhysical;
    status->AvailableVirtual = status->AvailablePhysical;
    if (status->TotalPhysical > 0 && status->AvailablePhysical > 0) {
        uint64_t used = status->TotalPhysical - status->AvailablePhysical;
        status->MemoryLoad = (XDWORD)((used * 100u) / status->TotalPhysical);
    }
    return TRUE;
#endif
}
