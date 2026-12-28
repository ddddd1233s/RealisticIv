package dev.realisticiv.integration;

import net.minecraft.entity.Entity;

/**
 * Optional server-side replacement for MTS ground operations.
 *
 * Implementations must calculate and validate the complete replacement for braking,
 * lateral grip/skid, and steering/yaw before mutating the vehicle. The mutation/commit
 * phase must be atomic and must not throw: if apply() returns false or throws, the
 * dispatcher runs stock MTS operations. Partial mutation followed by false/exception
 * would therefore apply stock physics on top of incomplete replacement effects.
 * Returning true means the entire ground-operation step has been committed.
 */
public interface MtsGroundOperationOverride {
    boolean apply(Entity vehicle) throws Exception;
}
