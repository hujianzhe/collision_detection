//
// Created by hujianzhe
//

#include "../inc/math_vec3.h"
#include "../inc/plane.h"
#include "../inc/cooking.h"

extern int Plane_Contain_Point(const CCTNum_t plane_v[3], const CCTNum_t plane_normal[3], const CCTNum_t p[3]) noexcept;

static CCTNum_t triangle_orient(const CCTNum_t a[3], const CCTNum_t b[3], const CCTNum_t c[3], const CCTNum_t normal[3]) noexcept {
	CCTNum_t ab[3], ac[3], n[3];
	mathVec3Sub(ab, b, a);
	mathVec3Sub(ac, c, a);
	mathVec3Cross(n, ab, ac);
	return mathVec3Dot(n, normal);
}

static int point_in_triangle(const CCTNum_t a[3], const CCTNum_t b[3], const CCTNum_t c[3], const CCTNum_t p[3], const CCTNum_t normal[3]) noexcept {
	return	triangle_orient(a, b, p, normal) >= CCTNum(0.0) &&
			triangle_orient(b, c, p, normal) >= CCTNum(0.0) &&
			triangle_orient(c, a, p, normal) >= CCTNum(0.0);
}

static unsigned int filter_winding_order_vertices(const CCTNum_t(*v)[3], unsigned int v_cnt, unsigned int* v_indices, int* err) noexcept {
	unsigned int i, n, si, ei;
	CCTNum_t se[3], ep[3], normal[3];
	const CCTNum_t* s, *e;
	int has_plane;

	s = v[0];
	si = 0;
	e = NULL;
	ei = 0;
	for (i = 1; i < v_cnt; ++i) {
		e = v[i];
		mathVec3Sub(se, e, s);
		if (mathVec3IsZero(se)) {
			e = NULL;
			continue;
		}
		ei = i;
		break;
	}
	if (!e) {
		*err = WINDING_COOKING_ERR_INVALID_VERTICES;
		return 0;
	}

	has_plane = 0;
	n = 0;
	for (i = ei + 1; i < v_cnt; ++i) {
		const CCTNum_t* p = v[i];
		if (has_plane && !Plane_Contain_Point(v[0], normal, p)) {
			*err = WINDING_COOKING_ERR_MORE_FACE;
			return 0;
		}
		mathVec3Sub(ep, p, e);
		if (mathVec3IsZero(ep)) {
			continue;
		}
		if (!mathVec3IsParallel(se, ep)) {
			if (!has_plane) {
				mathVec3Cross(normal, se, ep);
				mathVec3Normalized(normal, normal);
				has_plane = 1;
				v_indices[n++] = si;
			}
			v_indices[n++] = ei;
			s = e;
			si = ei;
			e = p;
			ei = i;
			mathVec3Copy(se, ep);
			continue;
		}
		if (mathVec3Dot(se, ep) < CCTNum(0.0)) {
			*err = WINDING_COOKING_ERR_INVALID_WINDING;
			return 0;
		}
		e = p;
		ei = i;
	}
	if (!has_plane) {
		*err = WINDING_COOKING_ERR_INVALID_WINDING;
		return 0;
	}
	mathVec3Sub(ep, v[0], e);
	if (!mathVec3IsZero(ep)) {
		if (mathVec3IsParallel(se, ep)) {
			if (mathVec3Dot(se, ep) < CCTNum(0.0)) {
				*err = WINDING_COOKING_ERR_INVALID_WINDING;
				return 0;
			}
		}
		else {
			v_indices[n++] = ei;
		}
	}
	if (n < 3) {
		*err = WINDING_COOKING_ERR_INVALID_VERTICES;
		return 0;
	}
	mathVec3Sub(se, v[0], v[v_indices[n - 1]]);
	mathVec3Sub(ep, v[v_indices[1]], v[0]);
	if (mathVec3IsParallel(se, ep)) {
		if (mathVec3Dot(se, ep) < CCTNum(0.0)) {
			*err = WINDING_COOKING_ERR_INVALID_WINDING;
			return 0;
		}
		for (i = 1; i < n; ++i) {
			v_indices[i - 1] = v_indices[i];
		}
		--n;
	}
	if (n < 3) {
		*err = WINDING_COOKING_ERR_INVALID_VERTICES;
		return 0;
	}
	return n;
}

static void calculate_winding_order_normal(const CCTNum_t(*v)[3], const unsigned int* v_indices, unsigned int v_indices_cnt, CCTNum_t normal[3]) noexcept {
	unsigned int i;
	const CCTNum_t* o = v[v_indices[0]];

	mathVec3Set(normal, CCTNum(0.0), CCTNum(0.0), CCTNum(0.0));
	for (i = 1; i + 1 < v_indices_cnt; ++i) {
		CCTNum_t se[3], ep[3], n[3];
		mathVec3Sub(se, v[v_indices[i]], o);
		mathVec3Sub(ep, v[v_indices[i + 1]], o);
		mathVec3Cross(n, se, ep);
		mathVec3Add(normal, normal, n);
	}
	mathVec3Normalized(normal, normal);
}

static int winding_order_segments_intersect(const CCTNum_t a[3], const CCTNum_t b[3], const CCTNum_t c[3], const CCTNum_t d[3], const CCTNum_t normal[3]) noexcept {
	unsigned int i;
	int cmp[2] = { 1, 1};
	const CCTNum_t* ls_ab[2] = { a, b };
	const CCTNum_t* ls_cd[2] = { c, d };
	CCTNum_t ls_ab_v[3], ls_ab_n[3], ls_cd_v[3], ls_cd_n[3];
	mathVec3Sub(ls_ab_v, b, a);
	mathVec3Cross(ls_ab_n, ls_ab_v, normal);
	mathVec3Sub(ls_cd_v, d, c);
	mathVec3Cross(ls_cd_n, ls_cd_v, normal);
	for (i = 0; i < 2; ++i) {
		CCTNum_t v[3], dot;
		mathVec3Sub(v, ls_cd[i], a);
		dot = mathVec3Dot(v, ls_ab_n);
		if (CCTNum_abs(dot) <= CCT_EPSILON) {
			CCTNum_t r[3];
			mathVec3Negate(v, v);
			mathVec3Sub(r, b, ls_cd[i]);
			if (mathVec3Dot(r, v) <= CCTNum(0.0)) {
				return 1;
			}
			continue;
		}
		if (dot < CCTNum(0.0)) {
			cmp[0] *= -1;
		}
	}
	for (i = 0; i < 2; ++i) {
		CCTNum_t v[3], dot;
		mathVec3Sub(v, ls_ab[i], c);
		dot = mathVec3Dot(v, ls_cd_n);
		if (CCTNum_abs(dot) <= CCT_EPSILON) {
			CCTNum_t r[3];
			mathVec3Negate(v, v);
			mathVec3Sub(r, d, ls_ab[i]);
			if (mathVec3Dot(r, v) <= CCTNum(0.0)) {
				return 1;
			}
			continue;
		}
		if (dot < CCTNum(0.0)) {
			cmp[1] *= -1;
		}
	}
	return cmp[0] < 0 && cmp[1] < 0;
}

static int winding_order_edges_self_intersect(const CCTNum_t(*v)[3], const unsigned int* v_indices, unsigned int cnt, const CCTNum_t normal[3]) noexcept {
	unsigned int i, j;
	for (i = 0; i < cnt; ++i) {
		for (j = i + 1; j < cnt; ++j) {
			const CCTNum_t* a = v[v_indices[i]];
			const CCTNum_t* b = v[v_indices[(i + 1) % cnt]];
			const CCTNum_t* c = v[v_indices[j]];
			const CCTNum_t* d = v[v_indices[(j + 1) % cnt]];
			if (b == c || a == d) {
				continue;
			}
			if (winding_order_segments_intersect(a, b, c, d, normal)) {
				return 1;
			}
		}
	}
	return 0;
}

#ifdef __cplusplus
extern "C" {
#endif

const WindingCookingOutput_t* mathCookingWindingPlaneVertices(const CCTNum_t(*v)[3], unsigned int v_cnt, WindingCookingOutput_t* output, const CCTAllocator_t* ac) noexcept {
	unsigned int i, v_indices_cnt, tri_cnt, clip_v_indices_cnt;
	unsigned int* v_indices = NULL, *clip_v_indices = NULL;
	unsigned int* tri_v_indices = NULL;
	CCTNum_t normal[3];

	output->err = WINDING_COOKING_ERR_UNKNOW;
	output->v_indices_cnt = 0;
	output->tri_v_indices_cnt = 0;
	output->v_indices = NULL;
	output->tri_v_indices = NULL;
	if (v_cnt < 3) {
		output->err = WINDING_COOKING_ERR_INVALID_VERTICES;
		return output;
	}
	if (!ac) {
		ac = CCTAllocator_stdc(NULL);
	}

	clip_v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(clip_v_indices[0]) * v_cnt);
	if (!clip_v_indices) {
		goto err;
	}
	clip_v_indices_cnt = filter_winding_order_vertices(v, v_cnt, clip_v_indices, &output->err);
	if (clip_v_indices_cnt < 3) {
		goto err;
	}
	if (clip_v_indices_cnt == 3) {
		tri_v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(tri_v_indices[0]) * (clip_v_indices_cnt - 2) * 3);
		if (!tri_v_indices) {
			goto err;
		}
		if (clip_v_indices_cnt != v_cnt) {
			v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(v_indices[0]) * 3);
			if (!v_indices) {
				goto err;
			}
			for (i = 0; i < 3; ++i) {
				v_indices[i] = clip_v_indices[i];
				tri_v_indices[i] = clip_v_indices[i];
			}
			ac->fn_free(ac, clip_v_indices);
		}
		else {
			v_indices = clip_v_indices;
			tri_v_indices[0] = clip_v_indices[0];
			tri_v_indices[1] = clip_v_indices[1];
			tri_v_indices[2] = clip_v_indices[2];
		}

		output->err = 0;
		output->v_indices = v_indices;
		output->v_indices_cnt = 3;
		output->tri_v_indices = tri_v_indices;
		output->tri_v_indices_cnt = 3;
		mathPlaneNormalByVertices3(v[v_indices[0]], v[v_indices[1]], v[v_indices[2]], output->normal);
		return output;
	}
	calculate_winding_order_normal(v, clip_v_indices, clip_v_indices_cnt, normal);
	if (winding_order_edges_self_intersect(v, clip_v_indices, clip_v_indices_cnt, normal)) {
		output->err = WINDING_COOKING_ERR_INVALID_WINDING;
		goto err;
	}
	tri_v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(tri_v_indices[0]) * (clip_v_indices_cnt - 2) * 3);
	if (!tri_v_indices) {
		goto err;
	}
	v_indices = (unsigned int*)ac->fn_malloc(ac, sizeof(v_indices[0]) * clip_v_indices_cnt);
	if (!v_indices) {
		goto err;
	}
	for (i = 0; i < clip_v_indices_cnt; ++i) {
		v_indices[i] = clip_v_indices[i];
	}
	v_indices_cnt = clip_v_indices_cnt;
	tri_cnt = 0;
	while (clip_v_indices_cnt > 3) {
		unsigned int n = clip_v_indices_cnt;
		for (i = 0; i < n; ++i) {
			unsigned int j;
			unsigned int i0 = i % n;
			unsigned int i1 = (i + 1) % n;
			unsigned int i2 = (i + 2) % n;
			const CCTNum_t* a = v[clip_v_indices[i0]];
			const CCTNum_t* b = v[clip_v_indices[i1]];
			const CCTNum_t* c = v[clip_v_indices[i2]];
			if (triangle_orient(a, b, c, normal) <= CCTNum(0.0)) {
				continue;
			}
			for (j = 0; j < n; ++j) {
				if (j == i0 || j == i1 || j == i2) {
					continue;
				}
				if (point_in_triangle(a, b, c, v[clip_v_indices[j]], normal)) {
					break;
				}
			}
			if (j < n) {
				continue;
			}
			tri_v_indices[tri_cnt * 3] = clip_v_indices[i0];
			tri_v_indices[tri_cnt * 3 + 1] = clip_v_indices[i1];
			tri_v_indices[tri_cnt * 3 + 2] = clip_v_indices[i2];
			++tri_cnt;
			--clip_v_indices_cnt;
			for (j = i1; j < clip_v_indices_cnt; ++j) {
				clip_v_indices[j] = clip_v_indices[j + 1];
			}
			break;
		}
		if (i >= n) {
			output->err = WINDING_COOKING_ERR_INVALID_VERTICES;
			goto err;
		}
	}
	tri_v_indices[tri_cnt * 3] = clip_v_indices[0];
	tri_v_indices[tri_cnt * 3 + 1] = clip_v_indices[1];
	tri_v_indices[tri_cnt * 3 + 2] = clip_v_indices[2];
	++tri_cnt;

	ac->fn_free(ac, clip_v_indices);
	output->err = 0;
	output->v_indices = v_indices;
	output->v_indices_cnt = v_indices_cnt;
	output->tri_v_indices = tri_v_indices;
	output->tri_v_indices_cnt = tri_cnt * 3;
	mathVec3Copy(output->normal, normal);
	return output;
err:
	ac->fn_free(ac, clip_v_indices);
	ac->fn_free(ac, v_indices);
	ac->fn_free(ac, tri_v_indices);
	return output;
}

#ifdef __cplusplus
}
#endif
