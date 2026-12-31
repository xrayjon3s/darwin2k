//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

#include <renderer.h>

#include <cstddef>
#include <stdexcept>
#include <string>

#define GLAD_GL_IMPLEMENTATION
#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <imageFile.h>

namespace viewer {

static const char *vertexShader = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;
uniform mat4 modelView;
uniform mat4 projection;
out vec3 eyePosition;
out vec3 eyeNormal;
out vec3 vertexColor;
void main() {
  vec4 p = modelView * vec4(position, 1);
  eyePosition = p.xyz;
  eyeNormal = mat3(modelView) * normal;
  vertexColor = color;
  gl_Position = projection * p;
}
)";

// One light near the camera, with the brightness of the old display.
static const char *fragmentShader = R"(#version 330 core
in vec3 eyePosition;
in vec3 eyeNormal;
in vec3 vertexColor;
uniform bool lit;
out vec4 fragmentColor;
void main() {
  vec3 c = vertexColor;
  if (lit) {
    vec3 light = normalize(vec3(0.1, 0.1, 1));
    vec3 toEye = normalize(-eyePosition);
    vec3 n = normalize(eyeNormal);
    if (dot(n, toEye) < 0) n = -n;
    float diffuse = max(dot(n, light), 0);
    float specular = pow(max(dot(n, normalize(light + toEye)), 0), 90);
    c = c * (0.3 + 0.7 * diffuse) + vec3(0.25 * specular);
  }
  fragmentColor = vec4(c, 1);
}
)";

static GLuint compile(GLenum type, const char *source) {
  GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &source, nullptr);
  glCompileShader(shader);
  GLint ok = 0;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[1000] = "";
    glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
    throw std::runtime_error(std::string("can't compile shader: ") + log);
  }
  return shader;
}

static void setAttribute(GLuint index, std::size_t stride, std::size_t offset) {
  glEnableVertexAttribArray(index);
  glVertexAttribPointer(index, 3, GL_FLOAT, GL_FALSE,
                        static_cast<GLsizei>(stride),
                        reinterpret_cast<const void *>(offset));
}

static void setMatrix(int location, const Mat4 &m) {
  float values[16];
  for (int i = 0; i < 16; i++) values[i] = static_cast<float>(m[i]);
  glUniformMatrix4fv(location, 1, GL_FALSE, values);
}

Renderer::Renderer(void) {
  if (!gladLoadGL(glfwGetProcAddress) || !GLAD_GL_VERSION_3_3) {
    throw std::runtime_error("OpenGL 3.3 is not available");
  }

  GLuint vertex = compile(GL_VERTEX_SHADER, vertexShader);
  GLuint fragment = compile(GL_FRAGMENT_SHADER, fragmentShader);
  program_ = glCreateProgram();
  glAttachShader(program_, vertex);
  glAttachShader(program_, fragment);
  glLinkProgram(program_);
  glDeleteShader(vertex);
  glDeleteShader(fragment);
  GLint ok = 0;
  glGetProgramiv(program_, GL_LINK_STATUS, &ok);
  if (!ok) throw std::runtime_error("can't link shaders");
  modelViewLocation_ = glGetUniformLocation(program_, "modelView");
  projectionLocation_ = glGetUniformLocation(program_, "projection");
  litLocation_ = glGetUniformLocation(program_, "lit");

  glGenVertexArrays(1, &lines_.vertexArray);
  glGenBuffers(1, &lines_.vertexBuffer);
  glBindVertexArray(lines_.vertexArray);
  glBindBuffer(GL_ARRAY_BUFFER, lines_.vertexBuffer);
  setAttribute(0, sizeof(LineSet::Point), offsetof(LineSet::Point, position));
  setAttribute(2, sizeof(LineSet::Point), offsetof(LineSet::Point, color));
  glBindVertexArray(0);
}

Renderer::~Renderer(void) {
  while (!meshes_.empty()) removeMesh(meshes_.begin()->first);
  glDeleteBuffers(1, &lines_.vertexBuffer);
  glDeleteVertexArrays(1, &lines_.vertexArray);
  glDeleteProgram(program_);
}

int Renderer::addMesh(const Mesh &mesh) {
  Buffers b;
  b.count = static_cast<int>(mesh.vertices.size());
  glGenVertexArrays(1, &b.vertexArray);
  glGenBuffers(1, &b.vertexBuffer);
  glBindVertexArray(b.vertexArray);
  glBindBuffer(GL_ARRAY_BUFFER, b.vertexBuffer);
  glBufferData(GL_ARRAY_BUFFER, mesh.vertices.size() * sizeof(Vertex),
               mesh.vertices.data(), GL_STATIC_DRAW);
  setAttribute(0, sizeof(Vertex), offsetof(Vertex, position));
  setAttribute(1, sizeof(Vertex), offsetof(Vertex, normal));
  setAttribute(2, sizeof(Vertex), offsetof(Vertex, color));
  glBindVertexArray(0);
  int id = nextId_++;
  meshes_[id] = b;
  return id;
}

void Renderer::removeMesh(int id) {
  auto it = meshes_.find(id);
  if (it == meshes_.end()) return;
  glDeleteBuffers(1, &it->second.vertexBuffer);
  glDeleteVertexArrays(1, &it->second.vertexArray);
  meshes_.erase(it);
}

void Renderer::begin(int x, int y, int width, int height,
                     const std::array<float, 3> &background, const Mat4 &view,
                     const Mat4 &projection) {
  view_ = view;
  glViewport(x, y, width, height);
  glScissor(x, y, width, height);
  glEnable(GL_SCISSOR_TEST);
  glEnable(GL_DEPTH_TEST);
  glDisable(GL_BLEND);
  glDisable(GL_CULL_FACE);
  glDepthMask(GL_TRUE);
  glClearColor(background[0], background[1], background[2], 1);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glUseProgram(program_);
  setMatrix(projectionLocation_, projection);
}

void Renderer::drawMesh(int id, const Mat4 &pose) {
  auto it = meshes_.find(id);
  if (it == meshes_.end()) return;
  setMatrix(modelViewLocation_, view_ * pose);
  glUniform1i(litLocation_, 1);
  glBindVertexArray(it->second.vertexArray);
  glDrawArrays(GL_TRIANGLES, 0, it->second.count);
}

void Renderer::drawLines(const LineSet &lines, bool onTop) {
  if (lines.points().empty()) return;
  setMatrix(modelViewLocation_, view_);
  glUniform1i(litLocation_, 0);
  glBindVertexArray(lines_.vertexArray);
  glBindBuffer(GL_ARRAY_BUFFER, lines_.vertexBuffer);
  glBufferData(GL_ARRAY_BUFFER, lines.points().size() * sizeof(LineSet::Point),
               lines.points().data(), GL_STREAM_DRAW);
  if (onTop) glDisable(GL_DEPTH_TEST);
  glLineWidth(2);
  glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(lines.points().size()));
  if (onTop) glEnable(GL_DEPTH_TEST);
}

void Renderer::end(void) {
  glBindVertexArray(0);
  glUseProgram(0);
  glDisable(GL_SCISSOR_TEST);
  glDisable(GL_DEPTH_TEST);
}

OffscreenImage::OffscreenImage(int width, int height)
    : width_(width), height_(height) {
  glGenFramebuffers(1, &framebuffer_);
  glGenRenderbuffers(2, renderbuffers_);
  glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
  glBindRenderbuffer(GL_RENDERBUFFER, renderbuffers_[0]);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_RGB8, width, height);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                            GL_RENDERBUFFER, renderbuffers_[0]);
  glBindRenderbuffer(GL_RENDERBUFFER, renderbuffers_[1]);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                            GL_RENDERBUFFER, renderbuffers_[1]);
}

OffscreenImage::~OffscreenImage(void) {
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteFramebuffers(1, &framebuffer_);
  glDeleteRenderbuffers(2, renderbuffers_);
}

static std::vector<char> readPixels(int width, int height, GLenum format,
                                    int channels) {
  std::vector<char> pixels(static_cast<std::size_t>(width) * height * channels);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, width, height, format, GL_UNSIGNED_BYTE, pixels.data());
  flipRows(&pixels, width * channels);
  return pixels;
}

std::vector<char> OffscreenImage::color(void) const {
  return readPixels(width_, height_, GL_RGB, 3);
}

std::vector<char> OffscreenImage::depth(void) const {
  return readPixels(width_, height_, GL_DEPTH_COMPONENT, 1);
}

double OffscreenImage::nearestDepth(int *x, int *y) const {
  std::vector<float> depths(static_cast<std::size_t>(width_) * height_);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, width_, height_, GL_DEPTH_COMPONENT, GL_FLOAT,
               depths.data());
  double best = 1, bestDistance = 0;
  int bestX = *x, bestY = *y;
  for (int row = 0; row < height_; row++) {
    double dy = height_ - 1 - row - *y;  // OpenGL starts at the bottom.
    for (int col = 0; col < width_; col++) {
      double depth = depths[static_cast<std::size_t>(row) * width_ + col];
      if (depth >= 1) continue;
      double dx = col - *x, distance = dx * dx + dy * dy;
      if (best >= 1 || distance < bestDistance) {
        best = depth;
        bestDistance = distance;
        bestX = col;
        bestY = height_ - 1 - row;
      }
    }
  }
  *x = bestX;
  *y = bestY;
  return best;
}

}  // namespace viewer
