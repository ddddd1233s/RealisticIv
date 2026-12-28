package dev.realisticiv.integration;

import net.minecraft.entity.Entity;

/**
 * Optional server-side replacement for MTS ground operations.
 *
 * Implementations must apply the complete replacement for braking, lateral grip/skid,
 * and steering/yaw before returning true. Returning false keeps the original MTS method.
 * Exceptions are treated as a request to keep stock physics.
 */
public interface MtsGroundOperationOverride {
    boolean apply(Entity vehicle) throws Exception;
}
