package dev.realisticiv.core;

import org.junit.Test;
import org.objectweb.asm.ClassReader;
import org.objectweb.asm.ClassWriter;
import org.objectweb.asm.Opcodes;
import org.objectweb.asm.tree.AbstractInsnNode;
import org.objectweb.asm.tree.ClassNode;
import org.objectweb.asm.tree.MethodInsnNode;
import org.objectweb.asm.tree.JumpInsnNode;
import org.objectweb.asm.tree.LabelNode;
import org.objectweb.asm.tree.MethodNode;

import static org.junit.Assert.*;

public class RealisticIVTransformerTest {
    private static final String TARGET =
            "minecrafttransportsimulator/entities/instances/AEntityVehicleD_Moving";

    @Test
    public void injectsHooksAtForceAndGroundOperationBoundaries() {
        ClassWriter writer = new ClassWriter(0);
        writer.visit(Opcodes.V1_8, Opcodes.ACC_PUBLIC | Opcodes.ACC_SUPER,
                TARGET, null, "java/lang/Object", null);
        MethodVisitorBuilder.addUpdateMethod(writer);

        byte[] transformed = new RealisticIVTransformer().transform(
                TARGET.replace('/', '.'), TARGET.replace('/', '.'), writer.toByteArray());

        ClassNode node = new ClassNode(Opcodes.ASM5);
        new ClassReader(transformed).accept(node, 0);
        MethodNode update = null;
        for (MethodNode method : node.methods) {
            if ("update".equals(method.name) && "()V".equals(method.desc)) {
                update = method;
                break;
            }
        }
        assertNotNull(update);

        int before = -1, force = -1, afterForce = -1, guard = -1, ground = -1, afterGround = -1, skipLabel = -1;
        int index = 0;
        for (AbstractInsnNode instruction = update.instructions.getFirst();
             instruction != null; instruction = instruction.getNext(), index++) {
            if (instruction instanceof LabelNode) {
                for (AbstractInsnNode candidate = update.instructions.getFirst();
                     candidate != null; candidate = candidate.getNext()) {
                    if (candidate instanceof JumpInsnNode
                            && ((JumpInsnNode) candidate).getOpcode() == Opcodes.IFEQ
                            && ((JumpInsnNode) candidate).label == instruction) {
                        skipLabel = index;
                    }
                }
            }
            if (!(instruction instanceof MethodInsnNode)) continue;
            String name = ((MethodInsnNode) instruction).name;
            if ("beforeMtsForces".equals(name)) before = index;
            if ("getForcesAndMotions".equals(name)) force = index;
            if ("afterMtsForces".equals(name)) afterForce = index;
            if ("shouldRunStockGroundOperations".equals(name)) guard = index;
            if ("performGroundOperations".equals(name)) ground = index;
            if ("afterMtsGroundOperations".equals(name)) afterGround = index;
        }

        assertTrue("pre-force callback must precede MTS force calculation", before >= 0 && before < force);
        assertTrue("post-force callback must follow MTS force calculation", force < afterForce);
        assertTrue("ground operations must follow force calculation", afterForce < ground);
        assertTrue("ground policy must be checked before stock ground operations",
                afterForce < guard && guard < ground);
        assertTrue("post-ground callback must follow ground operations", ground < afterGround);
        assertTrue("replacement skip target must converge before post-ground telemetry",
                skipLabel > ground && skipLabel < afterGround);
        boolean hasConditionalSkip = false;
        for (AbstractInsnNode instruction = update.instructions.getFirst();
             instruction != null; instruction = instruction.getNext()) {
            if (instruction instanceof JumpInsnNode
                    && ((JumpInsnNode) instruction).getOpcode() == Opcodes.IFEQ) {
                hasConditionalSkip = true;
            }
        }
        assertTrue("replacement success must be able to skip stock ground operations",
                hasConditionalSkip);
    }

    private static final class MethodVisitorBuilder {
        private static void addUpdateMethod(ClassWriter writer) {
            org.objectweb.asm.MethodVisitor update =
                    writer.visitMethod(Opcodes.ACC_PUBLIC, "update", "()V", null, null);
            update.visitCode();
            update.visitVarInsn(Opcodes.ALOAD, 0);
            update.visitMethodInsn(Opcodes.INVOKEVIRTUAL, TARGET,
                    "getForcesAndMotions", "()V", false);
            update.visitVarInsn(Opcodes.ALOAD, 0);
            update.visitMethodInsn(Opcodes.INVOKEVIRTUAL, TARGET,
                    "performGroundOperations", "()V", false);
            update.visitInsn(Opcodes.RETURN);
            update.visitMaxs(1, 1);
            update.visitEnd();

            org.objectweb.asm.MethodVisitor force =
                    writer.visitMethod(Opcodes.ACC_PROTECTED, "getForcesAndMotions", "()V", null, null);
            force.visitCode();
            force.visitInsn(Opcodes.RETURN);
            force.visitMaxs(0, 1);
            force.visitEnd();

            org.objectweb.asm.MethodVisitor ground =
                    writer.visitMethod(Opcodes.ACC_PROTECTED, "performGroundOperations", "()V", null, null);
            ground.visitCode();
            ground.visitInsn(Opcodes.RETURN);
            ground.visitMaxs(0, 1);
            ground.visitEnd();
            writer.visitEnd();
        }
    }
}
