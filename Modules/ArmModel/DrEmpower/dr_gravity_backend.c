#include "dr_gravity_backend.h"

#include <math.h>
#include <stddef.h>

static arm_vec3_t add(arm_vec3_t a, arm_vec3_t b)
{ arm_vec3_t r={{a.v[0]+b.v[0],a.v[1]+b.v[1],a.v[2]+b.v[2]}}; return r; }
static arm_vec3_t sub(arm_vec3_t a, arm_vec3_t b)
{ arm_vec3_t r={{a.v[0]-b.v[0],a.v[1]-b.v[1],a.v[2]-b.v[2]}}; return r; }
static arm_vec3_t scale(arm_vec3_t a, float s)
{ arm_vec3_t r={{a.v[0]*s,a.v[1]*s,a.v[2]*s}}; return r; }
static float dot(arm_vec3_t a, arm_vec3_t b)
{ return a.v[0]*b.v[0]+a.v[1]*b.v[1]+a.v[2]*b.v[2]; }
static arm_vec3_t cross(arm_vec3_t a, arm_vec3_t b)
{ arm_vec3_t r={{a.v[1]*b.v[2]-a.v[2]*b.v[1],a.v[2]*b.v[0]-a.v[0]*b.v[2],a.v[0]*b.v[1]-a.v[1]*b.v[0]}}; return r; }
static arm_vec3_t mv(const arm_mat3_t *m, arm_vec3_t v)
{
    arm_vec3_t r={{0.0f,0.0f,0.0f}};
    uint8_t i;
    for(i=0u;i<3u;++i) r.v[i]=m->m[i][0]*v.v[0]+m->m[i][1]*v.v[1]+m->m[i][2]*v.v[2];
    return r;
}
static arm_mat3_t mm(const arm_mat3_t *a, const arm_mat3_t *b)
{
    arm_mat3_t r={0}; uint8_t i,j,k;
    for(i=0u;i<3u;++i) for(j=0u;j<3u;++j) for(k=0u;k<3u;++k) r.m[i][j]+=a->m[i][k]*b->m[k][j];
    return r;
}
static arm_mat3_t axis_rotation(arm_vec3_t a, float q)
{
    const float c=cosf(q),s=sinf(q),t=1.0f-c;
    arm_mat3_t r={{{t*a.v[0]*a.v[0]+c,t*a.v[0]*a.v[1]-s*a.v[2],t*a.v[0]*a.v[2]+s*a.v[1]},
                   {t*a.v[0]*a.v[1]+s*a.v[2],t*a.v[1]*a.v[1]+c,t*a.v[1]*a.v[2]-s*a.v[0]},
                   {t*a.v[0]*a.v[2]-s*a.v[1],t*a.v[1]*a.v[2]+s*a.v[0],t*a.v[2]*a.v[2]+c}}};
    return r;
}
static uint8_t finite_vec(arm_vec3_t v)
{ return (isfinite(v.v[0])&&isfinite(v.v[1])&&isfinite(v.v[2]))?1u:0u; }
static uint8_t valid_rotation(const arm_mat3_t *r)
{
    uint8_t i,j,k;
    float determinant;
    for(i=0u;i<3u;++i) for(j=0u;j<3u;++j)
    {
        float product=0.0f;
        if(!isfinite(r->m[i][j])) return 0u;
        for(k=0u;k<3u;++k) product+=r->m[k][i]*r->m[k][j];
        if(!isfinite(product)||fabsf(product-((i==j)?1.0f:0.0f))>0.001f) return 0u;
    }
    determinant=r->m[0][0]*(r->m[1][1]*r->m[2][2]-r->m[1][2]*r->m[2][1])
               -r->m[0][1]*(r->m[1][0]*r->m[2][2]-r->m[1][2]*r->m[2][0])
               +r->m[0][2]*(r->m[1][0]*r->m[2][1]-r->m[1][1]*r->m[2][0]);
    return (isfinite(determinant)&&fabsf(determinant-1.0f)<=0.001f)?1u:0u;
}
static void zero(float *a){uint8_t i;for(i=0u;i<DR_ARM_JOINT_COUNT;++i)a[i]=0.0f;}

dr_gravity_backend_result_t DrGravityBackend_Compute(
    const dr_arm_model_parameters_t *model, const float q[DR_ARM_JOINT_COUNT],
    float load[DR_ARM_JOINT_COUNT], float comp[DR_ARM_JOINT_COUNT])
{
    arm_vec3_t origin[DR_ARM_JOINT_COUNT], axis[DR_ARM_JOINT_COUNT], com[DR_ARM_JOINT_COUNT];
    arm_vec3_t parent_origin;
    arm_mat3_t parent_rotation;
    uint8_t i,j;
    if(load!=NULL) zero(load);
    if(comp!=NULL) zero(comp);
    if((model==NULL)||(q==NULL)||(load==NULL)||(comp==NULL)) return DR_GRAVITY_BACKEND_INVALID_ARGUMENT;
    if((finite_vec(model->gravity_world_m_s2)==0u)||(finite_vec(model->base_position_m)==0u)||
       (valid_rotation(&model->base_rotation)==0u)) return DR_GRAVITY_BACKEND_INVALID_PARAM;
    parent_origin=model->base_position_m; parent_rotation=model->base_rotation;
    for(i=0u;i<DR_ARM_JOINT_COUNT;++i)
    {
        const dr_arm_model_link_t *link=&model->link[i];
        arm_mat3_t fixed,motion,world;
        float norm;
        if((!isfinite(q[i]))||(!isfinite(link->angle_offset_rad))||
           (valid_rotation(&link->parent_rotation)==0u)||(!isfinite(link->mass_kg))||(link->mass_kg<0.0f)||
           (finite_vec(link->parent_translation_m)==0u)||(finite_vec(link->axis_local)==0u)||
           (finite_vec(link->com_local_m)==0u)) return DR_GRAVITY_BACKEND_INVALID_PARAM;
        norm=dot(link->axis_local,link->axis_local);
        if(fabsf(norm-1.0f)>0.001f) return DR_GRAVITY_BACKEND_INVALID_PARAM;
        origin[i]=add(parent_origin,mv(&parent_rotation,link->parent_translation_m));
        fixed=mm(&parent_rotation,&link->parent_rotation);
        axis[i]=mv(&fixed,link->axis_local);
        motion=axis_rotation(link->axis_local,q[i]+link->angle_offset_rad);
        world=mm(&fixed,&motion);
        com[i]=add(origin[i],mv(&world,link->com_local_m));
        parent_origin=origin[i]; parent_rotation=world;
    }
    for(j=0u;j<DR_ARM_JOINT_COUNT;++j)
    {
        for(i=j;i<DR_ARM_JOINT_COUNT;++i)
            load[j]+=dot(cross(axis[j],sub(com[i],origin[j])),scale(model->gravity_world_m_s2,model->link[i].mass_kg));
        comp[j]=-load[j];
        if((!isfinite(load[j]))||(!isfinite(comp[j]))){zero(load);zero(comp);return DR_GRAVITY_BACKEND_INVALID_PARAM;}
    }
    return DR_GRAVITY_BACKEND_OK;
}
