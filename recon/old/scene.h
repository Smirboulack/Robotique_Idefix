#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <iostream>

using namespace glm;

std::ostream& operator<<(std::ostream& os, const vec2& dt){
    return os << "{" << dt.x << "," << dt.y << "}";
}

std::ostream& operator<<(std::ostream& os, const vec3& dt){
    return os << "{" << dt.x << "," << dt.y << "," << dt.z << "}";
}


struct Camera {
    vec3 pos;
    vec3 focal_dir; 
    vec3 up;
    vec2 resolution;
    float fov;


    Camera(vec3 pos, vec3 focal_dir, vec3 up, vec2 res, float fov):
        pos(pos), focal_dir(focal_dir), up(up), resolution(res), fov(fov) {
    }

    vec3 project(vec2 pixel) {
        float angle = radians(fov) / 2;
	    vec2 half_res = resolution * 0.5f;

        float o = tan(angle) * length(focal_dir);
        vec2 spacing = o / half_res;
        
        vec3 right = normalize(cross(focal_dir, {0,0,1}));
        vec3 ppoint = pos 
            + focal_dir 
            + (pixel.x - half_res.x) * right * spacing.x 
            + (pixel.y - half_res.y) * up * spacing.y;

        return ppoint;
    }
    
    vec3 project_floor(vec2 pixel) {
        // Collide with floor, when y = 0
        vec3 dir = normalize(project(pixel) - pos);

        float t = -pos.y/dir.y;

        return pos + t * dir;
    }
};
