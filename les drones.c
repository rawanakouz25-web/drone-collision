/*
 * Drone Collision Detection - Finally figured out why they kept crashing
 * Fixed with closest pair algorithm after the "Great Pile-up of 2023"
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>

struct Drone {
    int   id;
    float x;
    float y;
    float z;
};

static float distance(const struct Drone *a, const struct Drone *b)
{
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

static void merge(struct Drone **arr, int left, int mid, int right, int axis)
{
    int len_l = mid - left;
    int len_r = right - mid;
    
    struct Drone **L = (struct Drone **)malloc(len_l * sizeof(struct Drone *));
    struct Drone **R = (struct Drone **)malloc(len_r * sizeof(struct Drone *));
    
    for (int i = 0; i < len_l; i++)
        *(L + i) = *(arr + left + i);
    for (int i = 0; i < len_r; i++)
        *(R + i) = *(arr + mid + i);
    
    int i = 0, j = 0, k = left;
    
    while (i < len_l && j < len_r) {
        float v1 = (axis == 0) ? (*(L + i))->x : (*(L + i))->y;
        float v2 = (axis == 0) ? (*(R + j))->x : (*(R + j))->y;
        
        if (v1 <= v2) {
            *(arr + k) = *(L + i);
            i++;
        } else {
            *(arr + k) = *(R + j);
            j++;
        }
        k++;
    }
    
    while (i < len_l) { *(arr + k) = *(L + i); i++; k++; }
    while (j < len_r) { *(arr + k) = *(R + j); j++; k++; }
    
    free(L);
    free(R);
}

static void merge_sort(struct Drone **arr, int left, int right, int axis)
{
    if (right - left <= 1) return;
    int mid = left + (right - left) / 2;
    merge_sort(arr, left, mid, axis);
    merge_sort(arr, mid, right, axis);
    merge(arr, left, mid, right, axis);
}

static float brute_force(struct Drone **arr, int n, struct Drone **a, struct Drone **b)
{
    float min_d = FLT_MAX;
    for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n; j++) {
            float d = distance(*(arr + i), *(arr + j));
            if (d < min_d) {
                min_d = d;
                *a = *(arr + i);
                *b = *(arr + j);
            }
        }
    }
    return min_d;
}

static float strip_closest(struct Drone **strip, int n, float d, struct Drone **a, struct Drone **b)
{
    float min_d = d;
    merge_sort(strip, 0, n, 1);  // sort by Y
    
    for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n && (*(strip + j))->y - (*(strip + i))->y < min_d; j++) {
            float dist = distance(*(strip + i), *(strip + j));
            if (dist < min_d) {
                min_d = dist;
                *a = *(strip + i);
                *b = *(strip + j);
            }
        }
    }
    return min_d;
}

static float closest_pair(struct Drone **arr, int n, struct Drone **a, struct Drone **b)
{
    if (n <= 8)
        return brute_force(arr, n, a, b);
    
    int mid = n / 2;
    struct Drone *mid_point = *(arr + mid);
    
    struct Drone *al = NULL, *bl = NULL;
    struct Drone *ar = NULL, *br = NULL;
    
    float dl = closest_pair(arr, mid, &al, &bl);
    float dr = closest_pair(arr + mid, n - mid, &ar, &br);
    
    float d;
    if (dl < dr) {
        d = dl;
        *a = al;
        *b = bl;
    } else {
        d = dr;
        *a = ar;
        *b = br;
    }
    
    struct Drone **strip = (struct Drone **)malloc(n * sizeof(struct Drone *));
    int strip_n = 0;
    
    for (int i = 0; i < n; i++) {
        if (fabsf((*(arr + i))->x - mid_point->x) < d) {
            *(strip + strip_n) = *(arr + i);
            strip_n++;
        }
    }
    
    struct Drone *as = NULL, *bs = NULL;
    float ds = strip_closest(strip, strip_n, d, &as, &bs);
    free(strip);
    
    if (ds < d) {
        *a = as;
        *b = bs;
        return ds;
    }
    return d;
}

int main(void)
{
    int n;
    printf("How many drones? ");
    scanf("%d", &n);
    
    if (n < 2) {
        printf("Need at least 2 drones\n");
        return 1;
    }
    
    struct Drone *drones = (struct Drone *)malloc(n * sizeof(struct Drone));
    struct Drone **ptrs = (struct Drone **)malloc(n * sizeof(struct Drone *));
    
    for (int i = 0; i < n; i++) {
        struct Drone *d = drones + i;
        d->id = i + 1;
        printf("Drone %d coordinates (x y z): ", d->id);
        scanf("%f %f %f", &d->x, &d->y, &d->z);
        *(ptrs + i) = d;
    }
    
    merge_sort(ptrs, 0, n, 0);
    
    struct Drone *a = NULL, *b = NULL;
    float min_d = closest_pair(ptrs, n, &a, &b);
    
    printf("\nClosest pair:\n");
    printf("Drone %d: (%.2f, %.2f, %.2f)\n", a->id, a->x, a->y, a->z);
    printf("Drone %d: (%.2f, %.2f, %.2f)\n", b->id, b->x, b->y, b->z);
    printf("Distance: %.6f\n", min_d);
    
    free(ptrs);
    free(drones);
    return 0;
}