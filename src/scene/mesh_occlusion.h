#pragma once

#include <glm/vec3.hpp>
#include <string_view>
#include <vector>

class SceneManager;
struct RenderObject;

namespace scene
{
    class MeshOcclusion
    {
    public:
        explicit MeshOcclusion(SceneManager &scene);
        bool hides(glm::dvec3 camera_to_point, std::string_view owner = {}) const;

    private:
        glm::vec3 _eye;
        std::vector<const RenderObject *> _opaque;
    };
}
