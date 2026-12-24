#pragma once

#include "engine/assets/astc_loader.hpp"
#include "engine/core/binary_pack.hpp"
#include "engine/gfx/gl_loader.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace orr::assets {

enum class SurfaceTexSlot : uint8_t {
    AsphaltAlbedo = 0,
    AsphaltNormal = 1,
    AsphaltRough  = 2,
    CurbWear      = 3,
    BuildingAtlas = 4,
    Count         = 5,
};

// Startup-only ASTC 6x6 texture bank (512x512 seamless maps, ~118 KB each in assets/tex/).
// Automatically falls back to procedural GLSL detail noise whenever an .astc file is absent
// or the device GPU does not advertise GL_KHR_texture_compression_astc_ldr.
class TextureBank {
public:
    static constexpr const char* kDefaultPaths[static_cast<size_t>(SurfaceTexSlot::Count)] = {
        "assets/tex/asphalt_albedo.astc",
        "assets/tex/asphalt_normal.astc",
        "assets/tex/asphalt_rough.astc",
        "assets/tex/curb_wear.astc",
        "assets/tex/building_atlas.astc",
    };

    void init(const std::string& baseDir = "", bool astcSupported = false) {
        shutdown();
        astcSupported_ = astcSupported;
        if (!gl::genTextures || !gl::bindTexture) return;

        // Always allocate 5 tiny 1x1 fallback textures so GLSL samplers are always valid (zero UB)
        static constexpr uint8_t kFallback[4] = {128, 128, 255, 255};
        std::vector<uint8_t> blob;
        std::string err;

        for (size_t i = 0; i < slots_.size(); ++i) {
            gl::genTextures(1, &slots_[i].texId);
            gl::bindTexture(GL_TEXTURE_2D_V, slots_[i].texId);
            gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MIN_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
            gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MAG_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
            gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_S_V, static_cast<GLint>(0x2901u)); // GL_REPEAT
            gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_T_V, static_cast<GLint>(0x2901u));
            gl::texImage2D(GL_TEXTURE_2D_V, 0, static_cast<GLint>(GL_RGBA8_V), 1, 1, 0,
                           GL_RGBA_V, GL_UNSIGNED_BYTE_V, kFallback);

            if (!astcSupported_) continue;
            std::string fullPath = baseDir.empty() ? kDefaultPaths[i] : (baseDir + "/" + kDefaultPaths[i]);
            blob.clear();
            if (readBinaryFile(fullPath, blob, &err)) {
                if (uploadAstc6x6(blob.data(), blob.size(), slots_[i].texId, true)) {
                    slots_[i].loaded = true;
                    slots_[i].bytes = blob.size();
                    totalBytes_ += blob.size();
                    ++loadedCount_;
                }
            }
        }
        gl::bindTexture(GL_TEXTURE_2D_V, 0);
    }

    void bind(SurfaceTexSlot slot, uint32_t texUnit) const {
        size_t i = static_cast<size_t>(slot);
        if (i >= slots_.size() || !slots_[i].texId) return;
        gl::activeTexture(GL_TEXTURE0_V + texUnit);
        gl::bindTexture(GL_TEXTURE_2D_V, slots_[i].texId);
    }

    bool isLoaded(SurfaceTexSlot slot) const {
        size_t i = static_cast<size_t>(slot);
        return i < slots_.size() && slots_[i].loaded;
    }

    int loadedCount() const { return loadedCount_; }
    size_t loadedBytes() const { return totalBytes_; }

    void shutdown() {
        for (auto& s : slots_) {
            if (s.texId && gl::deleteTextures) gl::deleteTextures(1, &s.texId);
            s = Slot{};
        }
        loadedCount_ = 0;
        totalBytes_ = 0;
    }

private:
    struct Slot {
        GLuint texId = 0;
        size_t bytes = 0;
        bool loaded = false;
    };
    std::array<Slot, static_cast<size_t>(SurfaceTexSlot::Count)> slots_{};
    bool astcSupported_ = false;
    int loadedCount_ = 0;
    size_t totalBytes_ = 0;
};

} // namespace orr::assets
