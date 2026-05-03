#include "bsdf.h"

#include <algorithm>
#include <iostream>
#include <utility>

#include "application/visual_debugger.h"

using std::max;
using std::min;
using std::swap;

namespace CGL {

// Mirror BSDF //

    Vector3D MirrorBSDF::f(const Vector3D wo, const Vector3D wi) {
        return Vector3D();
    }

    Vector3D MirrorBSDF::sample_f(const Vector3D wo, Vector3D* wi, double* pdf) {
        reflect(wo, wi);
        *pdf = 1;
        return reflectance / abs_cos_theta(*wi);
    }

    void MirrorBSDF::render_debugger_node()
    {
        if (ImGui::TreeNode(this, "Mirror BSDF"))
        {
            DragDouble3("Reflectance", &reflectance[0], 0.005);
            ImGui::TreePop();
        }
    }

// Microfacet BSDF //

    double MicrofacetBSDF::G(const Vector3D wo, const Vector3D wi) {
        // Shadowing masking term
        return 1.0 / (1.0 + Lambda(wi) + Lambda(wo));
    }

    double MicrofacetBSDF::D(const Vector3D h) {
        // Compute Beckmann normal distribution function (NDF) here.
        // You will need the roughness alpha.
        double thetaH = getTheta(h);
        return exp(-pow(tan(thetaH), 2) / pow(alpha, 2)) /
               (PI * pow(alpha, 2) * pow(cos(thetaH), 4));
    }

    Vector3D MicrofacetBSDF::F(const Vector3D wi) {
        // Compute Fresnel term for reflection on dielectric-conductor interface.
        // You will need both eta and etaK, both of which are Vector3D.
        double thetaI = getTheta(wi);
        Vector3D n2_k2 = eta * eta + k * k;
        Vector3D r_s = (n2_k2 - 2 * eta * cos(thetaI) + pow(cos(thetaI), 2)) /
                       (n2_k2 + 2 * eta * cos(thetaI) + pow(cos(thetaI), 2));
        Vector3D r_p = (n2_k2 * pow(cos(thetaI), 2) - 2 * eta * cos(thetaI) + 1) /
                       (n2_k2 * pow(cos(thetaI), 2) + 2 * eta * cos(thetaI) + 1);
        return (r_s + r_p) / 2.0;
    }

    Vector3D MicrofacetBSDF::f(const Vector3D wo, const Vector3D wi) {
        // Implement microfacet model here.
        Vector3D n(0, 0, 1);
        double n_wi = dot(n, wi);
        double n_wo = dot(n, wo);
        if (n_wi <= 0 || n_wo <= 0) {
            return {0, 0, 0};
        }
        Vector3D h = (wi + wo).unit();
        return (F(wi) * G(wo, wi) * D(h)) / (4 * n_wi * n_wo );
    }

    Vector3D MicrofacetBSDF::sample_f(const Vector3D wo, Vector3D* wi, double* pdf) {
        // *Importance* sample Beckmann normal distribution function (NDF) here.
        // Note: You should fill in the sampled direction *wi and the corresponding *pdf,
        //       and return the sampled BRDF value.
        Vector2D r = sampler.get_sample();
        double thetaH = atan(sqrt(-pow(alpha, 2) * log(1 - r.x)));
        double phiH = 2 * PI * r.y;
        Vector3D h = Vector3D(sin(thetaH) * cos(phiH), sin(thetaH) * sin(phiH), cos(thetaH));
        // Reflect wo w.r.t h
        *wi = -wo + 2 * dot(wo, h) * h;
        wi->normalize();
        // Check if sampled wi is valid, if not, return 0 pdf and 0 BRDF
        if (wi->z <= 0) {
            *pdf = 0;
            return {0, 0, 0};
        }
        // Calculate PDF
        double theta_PDF = (2 * sin(thetaH) * exp(-pow(tan(thetaH), 2) / pow(alpha, 2))) /
                           (pow(alpha, 2) * pow(cos(thetaH), 3));
        double phi_PDF = 1 / (2 * PI);
        double omega_PDF = theta_PDF * phi_PDF / sin(thetaH);
        *pdf = omega_PDF / (4 * dot(*wi, h));
        // Return BRDF
        return MicrofacetBSDF::f(wo, *wi);
    }

    void MicrofacetBSDF::render_debugger_node()
    {
        if (ImGui::TreeNode(this, "Micofacet BSDF"))
        {
            DragDouble3("eta", &eta[0], 0.005);
            DragDouble3("K", &k[0], 0.005);
            DragDouble("alpha", &alpha, 0.005);
            ImGui::TreePop();
        }
    }

// Refraction BSDF //

    Vector3D RefractionBSDF::f(const Vector3D wo, const Vector3D wi) {
        return Vector3D();
    }

    Vector3D RefractionBSDF::sample_f(const Vector3D wo, Vector3D* wi, double* pdf) {
        if (!refract(wo, wi, ior)) return {}; // Internal reflection.
        *pdf = 1;
        double eta = wo.z > 0 ? 1. / ior : ior;
        return transmittance / (abs_cos_theta(wo) * pow(eta, 2));
    }

    void RefractionBSDF::render_debugger_node()
    {
        if (ImGui::TreeNode(this, "Refraction BSDF"))
        {
            DragDouble3("Transmittance", &transmittance[0], 0.005);
            DragDouble("ior", &ior, 0.005);
            ImGui::TreePop();
        }
    }

// Glass BSDF //

    Vector3D GlassBSDF::f(const Vector3D wo, const Vector3D wi) {
        return Vector3D();
    }

    Vector3D GlassBSDF::sample_f(const Vector3D wo, Vector3D* wi, double* pdf) {
        if (!refract(wo, wi, ior)) {
            // Total internal reflection.
            reflect(wo, wi);
            *pdf = 1;
            return reflectance / abs_cos_theta(*wi);
        }
        // Compute Fresnel coefficient.
        double R_0 = pow((1 - ior) / (1 + ior), 2);
        double R = R_0 + (1 - R_0) * pow(1 - abs_cos_theta(wo), 5);
        // Probabilistically reflect or refract.
        if (coin_flip(R)) {
            reflect(wo, wi);
            *pdf = R;
            return R * reflectance / abs_cos_theta(*wi);
        }
        // Proceed with refraction.
        *pdf = 1 - R;
        double eta = wo.z > 0 ? 1. / ior : ior;
        return (1 - R) * transmittance / (abs_cos_theta(*wi) * pow(eta, 2));
    }

    void GlassBSDF::render_debugger_node()
    {
        if (ImGui::TreeNode(this, "Refraction BSDF"))
        {
            DragDouble3("Reflectance", &reflectance[0], 0.005);
            DragDouble3("Transmittance", &transmittance[0], 0.005);
            DragDouble("ior", &ior, 0.005);
            ImGui::TreePop();
        }
    }

    void BSDF::reflect(const Vector3D wo, Vector3D* wi) {
        *wi = Vector3D(-wo.x, -wo.y, wo.z);
    }

    bool BSDF::refract(const Vector3D wo, Vector3D* wi, double ior) {
        // Use Snell's Law to refract wo surface and store result ray in wi.
        double eta = wo.z > 0 ? 1. / ior : ior;
        double wi_z2 = 1 - pow(eta, 2) * (1 - pow(wo.z, 2));
        if (wi_z2 < 0) return false; // Internal reflection.
        int sign = wo.z > 0 ? -1 : 1;
        *wi = Vector3D(-eta * wo.x, -eta * wo.y, sign * sqrt(wi_z2));
        return true;
    }

} // namespace CGL
