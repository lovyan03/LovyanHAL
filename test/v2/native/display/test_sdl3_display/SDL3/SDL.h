// SPDX-License-Identifier: MIT
// Minimal fake SDL3 header scoped solely to test_sdl3_display.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SDL_Window SDL_Window;
typedef struct SDL_Renderer SDL_Renderer;
typedef struct SDL_Texture SDL_Texture;

typedef uint64_t SDL_WindowFlags;

enum {
    SDL_INIT_VIDEO = 0x00000020u,
};

enum {
    SDL_WINDOW_HIDDEN = 0x00000008u,
};

enum {
    SDL_PIXELFORMAT_RGBA32 = 0x16462004u,
};

enum {
    SDL_TEXTUREACCESS_STREAMING = 1,
};

enum {
    SDL_SCALEMODE_NEAREST = 0,
};

typedef enum SDL_FlipMode {
    SDL_FLIP_NONE       = 0,
    SDL_FLIP_HORIZONTAL = 1,
    SDL_FLIP_VERTICAL   = 2,
} SDL_FlipMode;

enum {
    SDL_EVENT_QUIT                   = 0x100u,
    SDL_EVENT_WINDOW_MOUSE_LEAVE     = 0x20Au,
    SDL_EVENT_WINDOW_FOCUS_LOST      = 0x20Cu,
    SDL_EVENT_WINDOW_CLOSE_REQUESTED = 0x20Eu,
    SDL_EVENT_MOUSE_MOTION           = 0x400u,
    SDL_EVENT_MOUSE_BUTTON_DOWN      = 0x401u,
    SDL_EVENT_MOUSE_BUTTON_UP        = 0x402u,
};

enum {
    SDL_BUTTON_LEFT = 1u,
};

typedef struct SDL_WindowEvent {
    uint32_t type;
    uint32_t windowID;
} SDL_WindowEvent;

typedef struct SDL_MouseButtonEvent {
    uint32_t type;
    uint32_t windowID;
    uint8_t button;
    float x;
    float y;
} SDL_MouseButtonEvent;

typedef struct SDL_MouseMotionEvent {
    uint32_t type;
    uint32_t windowID;
    float x;
    float y;
} SDL_MouseMotionEvent;

typedef union SDL_Event {
    uint32_t type;
    SDL_WindowEvent window;
    SDL_MouseButtonEvent button;
    SDL_MouseMotionEvent motion;
} SDL_Event;

bool SDL_InitSubSystem(uint32_t flags);
void SDL_QuitSubSystem(uint32_t flags);

SDL_Window* SDL_CreateWindow(const char* title, int w, int h, SDL_WindowFlags flags);
void SDL_DestroyWindow(SDL_Window* window);
uint32_t SDL_GetWindowID(SDL_Window* window);
bool SDL_GetWindowSize(SDL_Window* window, int* w, int* h);
bool SDL_SetWindowSize(SDL_Window* window, int w, int h);

SDL_Renderer* SDL_CreateRenderer(SDL_Window* window, const char* name);
void SDL_DestroyRenderer(SDL_Renderer* renderer);

SDL_Texture* SDL_CreateTexture(SDL_Renderer* renderer, uint32_t format, int access, int w, int h);
void SDL_DestroyTexture(SDL_Texture* texture);
bool SDL_SetTextureScaleMode(SDL_Texture* texture, int scaleMode);
bool SDL_UpdateTexture(SDL_Texture* texture, const void* rect, const void* pixels, int pitch);
bool SDL_SetTextureColorMod(SDL_Texture* texture, uint8_t r, uint8_t g, uint8_t b);

bool SDL_SetRenderDrawColor(SDL_Renderer* renderer, uint8_t r, uint8_t g, uint8_t b, uint8_t a);
bool SDL_RenderClear(SDL_Renderer* renderer);
bool SDL_RenderTextureRotated(SDL_Renderer* renderer, SDL_Texture* texture, const void* srcrect, const void* dstrect,
                              double angle, const void* center, SDL_FlipMode flip);
bool SDL_RenderPresent(SDL_Renderer* renderer);

bool SDL_PollEvent(SDL_Event* event);

#ifdef __cplusplus
}
#endif
