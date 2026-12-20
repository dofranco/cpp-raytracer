#pragma once

/// <summary>
/// Available rendering output modes.
/// </summary>
enum RenderMode
{
    MODE_DISPLAY = 1,
    MODE_JPEG = 2
};

// Rendering configuration.
// Defined in main.cpp and accessed by the renderer.
extern int render_width;
extern int render_height;
extern unsigned int render_thread_count;

extern int mode;
extern char* filename;

/// <summary>
/// Allocates the image buffer for the configured resolution.
/// Must be called before rendering begins.
/// </summary>
void PrepareRenderBuffer();

/// <summary>
/// Initializes the OpenGL state used to display rendered pixels.
/// Must be called after creating the GLUT window.
/// </summary>
void init();

/// <summary>
/// GLUT display callback.
/// </summary>
void display();

/// <summary>
/// GLUT idle callback. Performs the render once and optionally
/// exports the completed image as a JPEG.
/// </summary>
void idle();
