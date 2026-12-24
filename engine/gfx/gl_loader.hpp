#pragma once

#include <cstddef>
#include <cstdint>

// Minimal self-contained OpenGL 3.3 Core loader (zero GLAD/GLEW bloat).
// Only declares the exact constants and entry points used by openroad_racer.

using GLenum = unsigned int;
using GLboolean = unsigned char;
using GLbitfield = unsigned int;
using GLbyte = signed char;
using GLshort = short;
using GLint = int;
using GLsizei = int;
using GLubyte = unsigned char;
using GLushort = unsigned short;
using GLuint = unsigned int;
using GLfloat = float;
using GLclampf = float;
using GLdouble = double;
using GLchar = char;
using GLsizeiptr = std::ptrdiff_t;
using GLintptr = std::ptrdiff_t;

constexpr GLboolean GL_FALSE_V = 0;
constexpr GLboolean GL_TRUE_V = 1;

constexpr GLbitfield GL_DEPTH_BUFFER_BIT_V = 0x00000100u;
constexpr GLbitfield GL_COLOR_BUFFER_BIT_V = 0x00004000u;

constexpr GLenum GL_TRIANGLES_V = 0x0004u;
constexpr GLenum GL_TRIANGLE_STRIP_V = 0x0005u;

constexpr GLenum GL_FRONT_AND_BACK_V = 0x0408u;
constexpr GLenum GL_BACK_V = 0x0405u;
constexpr GLenum GL_CULL_FACE_V = 0x0B44u;
constexpr GLenum GL_DEPTH_TEST_V = 0x0B71u;
constexpr GLenum GL_BLEND_V = 0x0BE2u;
constexpr GLenum GL_SRC_ALPHA_V = 0x0302u;
constexpr GLenum GL_ONE_MINUS_SRC_ALPHA_V = 0x0303u;
constexpr GLenum GL_LEQUAL_V = 0x0203u;
constexpr GLenum GL_LESS_V = 0x0201u;
constexpr GLenum GL_RGB_V = 0x1907u;
constexpr GLenum GL_UNSIGNED_BYTE_V = 0x1401u;
constexpr GLenum GL_UNSIGNED_INT_V = 0x1405u;
constexpr GLenum GL_FLOAT_V = 0x1406u;
constexpr GLenum GL_PACK_ALIGNMENT_V = 0x0D05u;

constexpr GLenum GL_ARRAY_BUFFER_V = 0x8892u;
constexpr GLenum GL_ELEMENT_ARRAY_BUFFER_V = 0x8893u;
constexpr GLenum GL_STATIC_DRAW_V = 0x88E4u;
constexpr GLenum GL_DYNAMIC_DRAW_V = 0x88E8u;

constexpr GLenum GL_FRAGMENT_SHADER_V = 0x8B30u;
constexpr GLenum GL_VERTEX_SHADER_V = 0x8B31u;
constexpr GLenum GL_COMPILE_STATUS_V = 0x8B81u;
constexpr GLenum GL_LINK_STATUS_V = 0x8B82u;

constexpr GLenum GL_TEXTURE_2D_V = 0x0DE1u;
constexpr GLenum GL_TEXTURE0_V = 0x84C0u;
constexpr GLenum GL_TEXTURE_MAG_FILTER_V = 0x2800u;
constexpr GLenum GL_TEXTURE_MIN_FILTER_V = 0x2801u;
constexpr GLenum GL_TEXTURE_WRAP_S_V = 0x2802u;
constexpr GLenum GL_TEXTURE_WRAP_T_V = 0x2803u;
constexpr GLenum GL_LINEAR_V = 0x2601u;
constexpr GLenum GL_CLAMP_TO_EDGE_V = 0x812Fu;
constexpr GLenum GL_RGBA_V = 0x1908u;
constexpr GLenum GL_RGBA8_V = 0x8058u;
constexpr GLenum GL_DEPTH_COMPONENT24_V = 0x81A6u;
constexpr GLenum GL_FRAMEBUFFER_V = 0x8D40u;
constexpr GLenum GL_RENDERBUFFER_V = 0x8D41u;
constexpr GLenum GL_COLOR_ATTACHMENT0_V = 0x8CE0u;
constexpr GLenum GL_DEPTH_ATTACHMENT_V = 0x8D00u;
constexpr GLenum GL_FRAMEBUFFER_COMPLETE_V = 0x8CD5u;

namespace orr::gl {

extern void (*clear)(GLbitfield mask);
extern void (*clearColor)(GLclampf r, GLclampf g, GLclampf b, GLclampf a);
extern void (*viewport)(GLint x, GLint y, GLsizei w, GLsizei h);
extern void (*enable)(GLenum cap);
extern void (*disable)(GLenum cap);
extern void (*cullFace)(GLenum mode);
extern void (*depthFunc)(GLenum func);
extern void (*depthMask)(GLboolean flag);
extern void (*blendFunc)(GLenum sfactor, GLenum dfactor);
extern void (*pixelStorei)(GLenum pname, GLint param);
extern void (*readPixels)(GLint x, GLint y, GLsizei w, GLsizei h, GLenum fmt, GLenum type, void* data);

extern void (*genBuffers)(GLsizei n, GLuint* buffers);
extern void (*deleteBuffers)(GLsizei n, const GLuint* buffers);
extern void (*bindBuffer)(GLenum target, GLuint buffer);
extern void (*bufferData)(GLenum target, GLsizeiptr size, const void* data, GLenum usage);
extern void (*bufferSubData)(GLenum target, GLintptr offset, GLsizeiptr size, const void* data);

extern void (*genVertexArrays)(GLsizei n, GLuint* arrays);
extern void (*deleteVertexArrays)(GLsizei n, const GLuint* arrays);
extern void (*bindVertexArray)(GLuint array);
extern void (*enableVertexAttribArray)(GLuint index);
extern void (*vertexAttribPointer)(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const void* pointer);
extern void (*vertexAttribDivisor)(GLuint index, GLuint divisor);

extern void (*drawArrays)(GLenum mode, GLint first, GLsizei count);
extern void (*drawElements)(GLenum mode, GLsizei count, GLenum type, const void* indices);
extern void (*drawElementsInstanced)(GLenum mode, GLsizei count, GLenum type, const void* indices, GLsizei instancecount);

extern GLuint (*createShader)(GLenum type);
extern void (*deleteShader)(GLuint shader);
extern void (*shaderSource)(GLuint shader, GLsizei count, const GLchar* const* string, const GLint* length);
extern void (*compileShader)(GLuint shader);
extern void (*getShaderiv)(GLuint shader, GLenum pname, GLint* params);
extern void (*getShaderInfoLog)(GLuint shader, GLsizei bufSize, GLsizei* length, GLchar* infoLog);

extern GLuint (*createProgram)();
extern void (*deleteProgram)(GLuint program);
extern void (*attachShader)(GLuint program, GLuint shader);
extern void (*linkProgram)(GLuint program);
extern void (*getProgramiv)(GLuint program, GLenum pname, GLint* params);
extern void (*getProgramInfoLog)(GLuint program, GLsizei bufSize, GLsizei* length, GLchar* infoLog);
extern void (*useProgram)(GLuint program);

extern GLint (*getUniformLocation)(GLuint program, const GLchar* name);
extern void (*uniform1i)(GLint loc, GLint v0);
extern void (*uniform1f)(GLint loc, GLfloat v0);
extern void (*uniform2f)(GLint loc, GLfloat v0, GLfloat v1);
extern void (*uniform3f)(GLint loc, GLfloat v0, GLfloat v1, GLfloat v2);
extern void (*uniform4f)(GLint loc, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3);
extern void (*uniform4fv)(GLint loc, GLsizei count, const GLfloat* value);
extern void (*uniformMatrix4fv)(GLint loc, GLsizei count, GLboolean transpose, const GLfloat* value);

extern void (*genTextures)(GLsizei n, GLuint* textures);
extern void (*deleteTextures)(GLsizei n, const GLuint* textures);
extern void (*bindTexture)(GLenum target, GLuint texture);
extern void (*activeTexture)(GLenum texture);
extern void (*texParameteri)(GLenum target, GLenum pname, GLint param);
extern void (*texImage2D)(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border, GLenum format, GLenum type, const void* data);
extern void (*compressedTexImage2D)(GLenum target, GLint level, GLenum internalformat, GLsizei width, GLsizei height, GLint border, GLsizei imageSize, const void* data);

extern void (*genFramebuffers)(GLsizei n, GLuint* framebuffers);
extern void (*deleteFramebuffers)(GLsizei n, const GLuint* framebuffers);
extern void (*bindFramebuffer)(GLenum target, GLuint framebuffer);
extern void (*framebufferTexture2D)(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level);
extern void (*framebufferRenderbuffer)(GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer);
extern GLenum (*checkFramebufferStatus)(GLenum target);

extern void (*genRenderbuffers)(GLsizei n, GLuint* renderbuffers);
extern void (*deleteRenderbuffers)(GLsizei n, const GLuint* renderbuffers);
extern void (*bindRenderbuffer)(GLenum target, GLuint renderbuffer);
extern void (*renderbufferStorage)(GLenum target, GLenum internalformat, GLsizei width, GLsizei height);

bool load();

} // namespace orr::gl
