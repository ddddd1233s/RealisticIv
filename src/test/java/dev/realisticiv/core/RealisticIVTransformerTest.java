package dev.realisticiv.core;

import org.junit.Test;
import org.objectweb.asm.ClassReader;
import org.objectweb.asm.ClassWriter;
import org.objectweb.asm.Opcodes;
import org.objectweb.asm.tree.AbstractInsnNode;
import org.objectweb.asm.tree.ClassNode;
import org.objectweb.asm.tree.MethodInsnNode;
import org.objectweb.asm.tree.MethodNode;

import static org.junit.Assert.*;

public class RealisticIVTransformerTest {
    private static final String TARGET =
            "minecrafttransportsimulator/entities/instances/AEntityVehicleD_Moving";

    @Test
    public void insertsHookImmediatelyBeforeMtsForceCalculation() {
        ClassWriter writer = new ClassWriter(0);
        writer.visit(Opcodes.V1_8, Opcodes.ACC_PUBLIC | Opcodes.ACC_SUPER,
                TARGET, null, "java/lang/Object", null);

        MethodVisitorBuilder.addForceMethod(writer);
        byte[] original = writer.toByteArray();

        byte[] transformed = new RealisticIVTransformer().transform(
                TARGET.replace('/', '.'), TARGET.replace('/', '.'), original);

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

        boolean beforeHookSeen = false;
        boolean forceCallSeenAfterBeforeHook = false;
        boolean afterHookSeen = false;
        for (AbstractInsnNode instruction = update.instructions.getFirst();
             instruction != null; instruction = instruction.getNext()) {
            if (!(instruction instanceof MethodInsnNode)) continue;
            MethodInsnNode call = (MethodInsnNode) instruction;
            if ("beforeMtsForces".equals(call.name)) {
                beforeHookSeen = true;
            } else if (beforeHookSeen && "getForcesAndMotions".equals(call.name)) {
                forceCallSeenAfterBeforeHook = true;
            } else if (forceCallSeenAfterBeforeHook && "afterMtsForces".equals(call.name)) {
                afterHookSeen = true;
                break;
            }
        }
        assertTrue("pre-force hook must be injected", beforeHookSeen);
        assertTrue("MTS force calculation must follow the pre-hook", forceCallSeenAfterBeforeHook);
        assertTrue("post-force hook must run after MTS force calculation", afterHookSeen);
    }

    private static final class MethodVisitorBuilder {
        private static void addForceMethod(ClassWriter writer) {
            org.objectweb.asm.MethodVisitor update =
                    writer.visitMethod(Opcodes.ACC_PUBLIC, "update", "()V", null, null);
            update.visitCode();
            update.visitVarInsn(Opcodes.ALOAD, 0);
            update.visitMethodInsn(Opcodes.INVOKEVIRTUAL, TARGET,
                    "getForcesAndMotions", "()V", false);
            update.visitInsn(Opcodes.RETURN);
            update.visitMaxs(1, 1);
            update.visitEnd();

            org.objectweb.asm.MethodVisitor force =
                    writer.visitMethod(Opcodes.ACC_PROTECTED, "getForcesAndMotions", "()V", null, null);
            force.visitCode();
            force.visitInsn(Opcodes.RETURN);
            force.visitMaxs(0, 1);
            force.visitEnd();
            writer.visitEnd();
        }
    }
}
