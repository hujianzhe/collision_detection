//
// Created by hujianzhe
//

#include "../inc/math_vec3.h"
#include "../inc/plane.h"
#include "../inc/cooking.h"

#ifdef __cplusplus
extern "C" {
#endif

const MeshCookingOutput_t* mathCookingWindingFaceExtrude(const CCTNum_t(*v)[3], const WindingCookingOutput_t* winding, const CCTNum_t dir[3], CCTNum_t len, const MeshCookingOption_t* opt, MeshCookingOutput_t* output, const CCTAllocator_t* ac) noexcept {
	unsigned int i, j, tri_v_indices_cnt;
	unsigned int* tri_v_indices = NULL;
	CCTNum_t(*vertices)[3] = NULL;
	CCTNum_t offset[3], normal[3];

	output->err = MESH_COOKING_ERR_UNKNOW;
	if (!ac) {
		ac = CCTAllocator_stdc(NULL);
	}

	if (CCTNum_abs(len) <= CCT_EPSILON) {
		mathCookingMesh(v, winding->tri_v_indices, winding->tri_v_indices_cnt, opt, output, ac);
		goto end;
	}
	mathPlaneNormalByVertices3(v[winding->tri_v_indices[0]], v[winding->tri_v_indices[1]], v[winding->tri_v_indices[2]], normal);
	if (CCTNum_abs(mathVec3Dot(dir, normal)) <= CCT_EPSILON) {
		goto end;
	}
	vertices = (CCTNum_t(*)[3])ac->fn_malloc(ac, sizeof(vertices[0]) * winding->v_indices_cnt * 2);
	if (!vertices) {
		goto end;
	}
	tri_v_indices_cnt = winding->tri_v_indices_cnt * 2 + winding->v_indices_cnt * 6;
	tri_v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(tri_v_indices[0]) * tri_v_indices_cnt);
	if (!tri_v_indices) {
		goto end;
	}
	mathVec3MultiplyScalar(offset, dir, len);
	for (i = 0; i < winding->v_indices_cnt; ++i) {
		mathVec3Copy(vertices[i], v[winding->v_indices[i]]);
		mathVec3Add(vertices[winding->v_indices_cnt + i], vertices[i], offset);
	}
	for (i = 0; i < winding->tri_v_indices_cnt; ++i) {
		unsigned int j;
		const CCTNum_t* tri_p = v[winding->tri_v_indices[i]];
		for (j = 0; j < winding->v_indices_cnt; ++j) {
			if (mathVec3Equal(tri_p, vertices[j])) {
				tri_v_indices[i] = j;
				break;
			}
		}
		if (j >= winding->v_indices_cnt) {
			goto end;
		}
	}
	for (; i < tri_v_indices_cnt - winding->v_indices_cnt * 6; ++i) {
		tri_v_indices[i] = tri_v_indices[i - winding->tri_v_indices_cnt] + winding->v_indices_cnt;
	}
	for (j = 0; j < winding->v_indices_cnt; ++j) {
		unsigned int next_j = (j + 1) % winding->v_indices_cnt;
		tri_v_indices[i++] = j;
		tri_v_indices[i++] = next_j;
		tri_v_indices[i++] = winding->v_indices_cnt + next_j;
		tri_v_indices[i++] = j;
		tri_v_indices[i++] = winding->v_indices_cnt + next_j;
		tri_v_indices[i++] = winding->v_indices_cnt + j;
	}

	mathCookingMesh((const CCTNum_t(*)[3])vertices, tri_v_indices, tri_v_indices_cnt, opt, output, ac);
end:
	ac->fn_free(ac, vertices);
	ac->fn_free(ac, tri_v_indices);
	return output;
}

#ifdef __cplusplus
}
#endif
