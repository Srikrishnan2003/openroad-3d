#include "engine/gfx/gl_loader.hpp"

#ifdef __ANDROID__
#include <GLES3/gl3.h>
#else
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#endif

#include <cstdio>

namespace orr::gl {

void (*clear)(GLbitfield) = nullptr;
void (*clearColor)(GLclampf, GLclampf, GLclampf, GLclampf) = nullptr;
void (*viewport)(GLint, GLint, GLsizei, GLsizei) = nullptr;
void (*enable)(GLenum) = nullptr;
void (*disable)(GLenum) = nullptr;
void (*cullFace)(GLenum) = nullptr;
void (*depthFunc)(GLenum) = nullptr;
void (*depthMask)(GLboolean) = nullptr;
void (*blendFunc)(GLenum, GLenum) = nullptr;
void (*pixelStorei)(GLenum, GLint) = nullptr;
void (*readPixels)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*) = nullptr;

void (*genBuffers)(GLsizei, GLuint*) = nullptr;
void (*deleteBuffers)(GLsizei, const GLuint*) = nullptr;
void (*bindBuffer)(GLenum, GLuint) = nullptr;
void (*bufferData)(GLenum, GLsizeiptr, const void*, GLenum) = nullptr;
void (*bufferSubData)(GLenum, GLintptr, GLsizeiptr, const void*) = nullptr;

void (*genVertexArrays)(GLsizei, GLuint*) = nullptr;
void (*deleteVertexArrays)(GLsizei, const GLuint*) = nullptr;
void (*bindVertexArray)(GLuint) = nullptr;
void (*enableVertexAttribArray)(GLuint) = nullptr;
void (*vertexAttribPointer)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) = nullptr;
void (*vertexAttribDivisor)(GLuint, GLuint) = nullptr;

void (*drawArrays)(GLenum, GLint, GLsizei) = nullptr;
void (*drawElements)(GLenum, GLsizei, GLenum, const void*) = nullptr;
void (*drawElementsInstanced)(GLenum, GLsizei, GLenum, const void*, GLsizei) = nullptr;

GLuint (*createShader)(GLenum) = nullptr;
void (*deleteShader)(GLuint) = nullptr;
void (*shaderSource)(GLuint, GLsizei, const GLchar* const*, const GLint*) = nullptr;
void (*compileShader)(GLuint) = nullptr;
void (*getShaderiv)(GLuint, GLenum, GLint*) = nullptr;
void (*getShaderInfoLog)(GLuint, GLsizei, GLsizei*, GLchar*) = nullptr;

GLuint (*createProgram)() = nullptr;
void (*deleteProgram)(GLuint) = nullptr;
void (*attachShader)(GLuint, GLuint) = nullptr;
void (*linkProgram)(GLuint) = nullptr;
void (*getProgramiv)(GLuint, GLenum, GLint*) = nullptr;
void (*getProgramInfoLog)(GLuint, GLsizei, GLsizei*, GLchar*) = nullptr;
void (*useProgram)(GLuint) = nullptr;

GLint (*getUniformLocation)(GLuint, const GLchar*) = nullptr;
void (*uniform1i)(GLint, GLint) = nullptr;
void (*uniform1f)(GLint, GLfloat) = nullptr;
void (*uniform2f)(GLint, GLfloat, GLfloat) = nullptr;
void (*uniform3f)(GLint, GLfloat, GLfloat, GLfloat) = nullptr;
void (*uniform4f)(GLint, GLfloat, GLfloat, GLfloat, GLfloat) = nullptr;
void (*uniform4fv)(GLint, GLsizei, const GLfloat*) = nullptr;
void (*uniformMatrix4fv)(GLint, GLsizei, GLboolean, const GLfloat*) = nullptr;

void (*genTextures)(GLsizei, GLuint*) = nullptr;
void (*deleteTextures)(GLsizei, const GLuint*) = nullptr;
void (*bindTexture)(GLenum, GLuint) = nullptr;
void (*activeTexture)(GLenum) = nullptr;
void (*texParameteri)(GLenum, GLenum, GLint) = nullptr;
void (*texImage2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*) = nullptr;
void (*compressedTexImage2D)(GLenum, GLint, GLenum, GLsizei, GLsizei, GLint, GLsizei, const void*) = nullptr;

void (*genFramebuffers)(GLsizei, GLuint*) = nullptr;
void (*deleteFramebuffers)(GLsizei, const GLuint*) = nullptr;
void (*bindFramebuffer)(GLenum, GLuint) = nullptr;
void (*framebufferTexture2D)(GLenum, GLenum, GLenum, GLuint, GLint) = nullptr;
void (*framebufferRenderbuffer)(GLenum, GLenum, GLenum, GLuint) = nullptr;
GLenum (*checkFramebufferStatus)(GLenum) = nullptr;

void (*genRenderbuffers)(GLsizei, GLuint*) = nullptr;
void (*deleteRenderbuffers)(GLsizei, const GLuint*) = nullptr;
void (*bindRenderbuffer)(GLenum, GLuint) = nullptr;
void (*renderbufferStorage)(GLenum, GLenum, GLsizei, GLsizei) = nullptr;

#ifdef __ANDROID__

bool load() {
    clear = ::glClear;
    clearColor = ::glClearColor;
    viewport = ::glViewport;
    enable = ::glEnable;
    disable = ::glDisable;
    cullFace = ::glCullFace;
    depthFunc = ::glDepthFunc;
    depthMask = ::glDepthMask;
    blendFunc = ::glBlendFunc;
    pixelStorei = ::glPixelStorei;
    readPixels = ::glReadPixels;

    genBuffers = ::glGenBuffers;
    deleteBuffers = ::glDeleteBuffers;
    bindBuffer = ::glBindBuffer;
    bufferData = ::glBufferData;
    bufferSubData = ::glBufferSubData;

    genVertexArrays = ::glGenVertexArrays;
    deleteVertexArrays = ::glDeleteVertexArrays;
    bindVertexArray = ::glBindVertexArray;
    enableVertexAttribArray = ::glEnableVertexAttribArray;
    vertexAttribPointer = ::glVertexAttribPointer;
    vertexAttribDivisor = ::glVertexAttribDivisor;

    drawArrays = ::glDrawArrays;
    drawElements = ::glDrawElements;
    drawElementsInstanced = ::glDrawElementsInstanced;

    createShader = ::glCreateShader;
    deleteShader = ::glDeleteShader;
    shaderSource = ::glShaderSource;
    compileShader = ::glCompileShader;
    getShaderiv = ::glGetShaderiv;
    getShaderInfoLog = ::glGetShaderInfoLog;

    createProgram = ::glCreateProgram;
    deleteProgram = ::glDeleteProgram;
    attachShader = ::glAttachShader;
    linkProgram = ::glLinkProgram;
    getProgramiv = ::glGetProgramiv;
    getProgramInfoLog = ::glGetProgramInfoLog;
    useProgram = ::glUseProgram;

    getUniformLocation = ::glGetUniformLocation;
    uniform1i = ::glUniform1i;
    uniform1f = ::glUniform1f;
    uniform2f = ::glUniform2f;
    uniform3f = ::glUniform3f;
    uniform4f = ::glUniform4f;
    uniform4fv = ::glUniform4fv;
    uniformMatrix4fv = ::glUniformMatrix4fv;

    genTextures = ::glGenTextures;
    deleteTextures = ::glDeleteTextures;
    bindTexture = ::glBindTexture;
    activeTexture = ::glActiveTexture;
    texParameteri = ::glTexParameteri;
    texImage2D = ::glTexImage2D;
    compressedTexImage2D = ::glCompressedTexImage2D;

    genFramebuffers = ::glGenFramebuffers;
    deleteFramebuffers = ::glDeleteFramebuffers;
    bindFramebuffer = ::glBindFramebuffer;
    framebufferTexture2D = ::glFramebufferTexture2D;
    framebufferRenderbuffer = ::glFramebufferRenderbuffer;
    checkFramebufferStatus = ::glCheckFramebufferStatus;

    genRenderbuffers = ::glGenRenderbuffers;
    deleteRenderbuffers = ::glDeleteRenderbuffers;
    bindRenderbuffer = ::glBindRenderbuffer;
    renderbufferStorage = ::glRenderbufferStorage;
    return true;
}

#else

namespace {
template <typename Fn>
bool loadSym(Fn& fn, const char* name) {
    fn = reinterpret_cast<Fn>(glfwGetProcAddress(name));
    if (!fn) {
        std::fprintf(stderr, "[GL] Missing required symbol: %s\n", name);
        return false;
    }
    return true;
}
} // namespace

bool load() {
    bool ok = true;
    ok &= loadSym(clear, "glClear");
    ok &= loadSym(clearColor, "glClearColor");
    ok &= loadSym(viewport, "glViewport");
    ok &= loadSym(enable, "glEnable");
    ok &= loadSym(disable, "glDisable");
    ok &= loadSym(cullFace, "glCullFace");
    ok &= loadSym(depthFunc, "glDepthFunc");
    ok &= loadSym(depthMask, "glDepthMask");
    ok &= loadSym(blendFunc, "glBlendFunc");
    ok &= loadSym(pixelStorei, "glPixelStorei");
    ok &= loadSym(readPixels, "glReadPixels");

    ok &= loadSym(genBuffers, "glGenBuffers");
    ok &= loadSym(deleteBuffers, "glDeleteBuffers");
    ok &= loadSym(bindBuffer, "glBindBuffer");
    ok &= loadSym(bufferData, "glBufferData");
    ok &= loadSym(bufferSubData, "glBufferSubData");

    ok &= loadSym(genVertexArrays, "glGenVertexArrays");
    ok &= loadSym(deleteVertexArrays, "glDeleteVertexArrays");
    ok &= loadSym(bindVertexArray, "glBindVertexArray");
    ok &= loadSym(enableVertexAttribArray, "glEnableVertexAttribArray");
    ok &= loadSym(vertexAttribPointer, "glVertexAttribPointer");
    ok &= loadSym(vertexAttribDivisor, "glVertexAttribDivisor");

    ok &= loadSym(drawArrays, "glDrawArrays");
    ok &= loadSym(drawElements, "glDrawElements");
    ok &= loadSym(drawElementsInstanced, "glDrawElementsInstanced");

    ok &= loadSym(createShader, "glCreateShader");
    ok &= loadSym(deleteShader, "glDeleteShader");
    ok &= loadSym(shaderSource, "glShaderSource");
    ok &= loadSym(compileShader, "glCompileShader");
    ok &= loadSym(getShaderiv, "glGetShaderiv");
    ok &= loadSym(getShaderInfoLog, "glGetShaderInfoLog");

    ok &= loadSym(createProgram, "glCreateProgram");
    ok &= loadSym(deleteProgram, "glDeleteProgram");
    ok &= loadSym(attachShader, "glAttachShader");
    ok &= loadSym(linkProgram, "glLinkProgram");
    ok &= loadSym(getProgramiv, "glGetProgramiv");
    ok &= loadSym(getProgramInfoLog, "glGetProgramInfoLog");
    ok &= loadSym(useProgram, "glUseProgram");

    ok &= loadSym(getUniformLocation, "glGetUniformLocation");
    ok &= loadSym(uniform1i, "glUniform1i");
    ok &= loadSym(uniform1f, "glUniform1f");
    ok &= loadSym(uniform2f, "glUniform2f");
    ok &= loadSym(uniform3f, "glUniform3f");
    ok &= loadSym(uniform4f, "glUniform4f");
    ok &= loadSym(uniform4fv, "glUniform4fv");
    ok &= loadSym(uniformMatrix4fv, "glUniformMatrix4fv");

    ok &= loadSym(genTextures, "glGenTextures");
    ok &= loadSym(deleteTextures, "glDeleteTextures");
    ok &= loadSym(bindTexture, "glBindTexture");
    ok &= loadSym(activeTexture, "glActiveTexture");
    ok &= loadSym(texParameteri, "glTexParameteri");
    ok &= loadSym(texImage2D, "glTexImage2D");
    ok &= loadSym(compressedTexImage2D, "glCompressedTexImage2D");

    ok &= loadSym(genFramebuffers, "glGenFramebuffers");
    ok &= loadSym(deleteFramebuffers, "glDeleteFramebuffers");
    ok &= loadSym(bindFramebuffer, "glBindFramebuffer");
    ok &= loadSym(framebufferTexture2D, "glFramebufferTexture2D");
    ok &= loadSym(framebufferRenderbuffer, "glFramebufferRenderbuffer");
    ok &= loadSym(checkFramebufferStatus, "glCheckFramebufferStatus");

    ok &= loadSym(genRenderbuffers, "glGenRenderbuffers");
    ok &= loadSym(deleteRenderbuffers, "glDeleteRenderbuffers");
    ok &= loadSym(bindRenderbuffer, "glBindRenderbuffer");
    ok &= loadSym(renderbufferStorage, "glRenderbufferStorage");
    return ok;
}

#endif

} // namespace orr::gl
