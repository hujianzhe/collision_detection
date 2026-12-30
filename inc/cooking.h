//
// Created by hujianzhe
//

#ifndef	UTIL_C_CRT_GEOMETRY_COOKING_H
#define	UTIL_C_CRT_GEOMETRY_COOKING_H

#include "geometry_def.h"

typedef struct MeshCookingOption_t {
	int tri_merged;
	CCTNum_t tri_edge_min_len;
	CCTNum_t tri_min_degree;
} MeshCookingOption_t;

enum {
	MESH_COOKING_ERR_INVALID_TRIANGLES = 1,
	MESH_COOKING_ERR_ISOLATE_VERTICES = 2,

	WINDING_COOKING_ERR_INVALID_VERTICES = 3,
	WINDING_COOKING_ERR_MORE_FACE = 4,
	WINDING_COOKING_ERR_INVALID_WINDING = 5,

	MESH_COOKING_ERR_UNKNOW = 100,
	WINDING_COOKING_ERR_UNKNOW = 101
};

typedef struct MeshCookingOutput_t {
	GeometryMesh_t* mesh_ptr;
	int err;
	union {
		CCTNum_t invalid_tri_v[3][3];
		CCTNum_t isolate_v[3];
	};
} MeshCookingOutput_t;

typedef struct WindingCookingOutput_t {
	int err;
	unsigned int v_indices_cnt;
	unsigned int tri_v_indices_cnt;
	unsigned int* v_indices;
	unsigned int* tri_v_indices;
	CCTNum_t normal[3];
} WindingCookingOutput_t;

#ifdef	__cplusplus
extern "C" {
#endif

__declspec_dll int mathCookingConvexHull(const CCTNum_t(*v)[3], unsigned int v_cnt, unsigned int** ret_tri_v_indices, unsigned int* ret_tri_v_indices_cnt, const CCTAllocator_t* ac) noexcept;
__declspec_dll const WindingCookingOutput_t* mathCookingWindingPlaneVertices(const CCTNum_t(*v)[3], unsigned int v_cnt, WindingCookingOutput_t* output, const CCTAllocator_t* ac) noexcept;
__declspec_dll const MeshCookingOutput_t* mathCookingWindingFaceExtrude(const CCTNum_t(*v)[3], const WindingCookingOutput_t* winding, const CCTNum_t dir[3], CCTNum_t len, const MeshCookingOption_t* opt, MeshCookingOutput_t* output, const CCTAllocator_t* ac) noexcept;
__declspec_dll const MeshCookingOutput_t* mathCookingMesh(const CCTNum_t(*v)[3], const unsigned int* tri_v_indices, unsigned int tri_v_indices_cnt, const MeshCookingOption_t* opt, MeshCookingOutput_t* output, const CCTAllocator_t* ac) noexcept;

#ifdef	__cplusplus
}
#endif

#endif
