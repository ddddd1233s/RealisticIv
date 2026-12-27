package dev.realisticiv.physics;
public enum Surface {
    ASPHALT(1.00), CONCRETE(0.95), GRAVEL(0.72), DIRT(0.62),
    GRASS(0.52), SAND(0.42), ICE(0.12), MUD(0.30);
    public final double grip;
    Surface(double grip) { this.grip = grip; }
}
