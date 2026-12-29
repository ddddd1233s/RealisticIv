package dev.realisticiv.core;

import net.minecraft.launchwrapper.IClassTransformer;
import org.objectweb.asm.ClassReader;
import org.objectweb.asm.ClassWriter;
import org.objectweb.asm.Opcodes;
import org.objectweb.asm.tree.AbstractInsnNode;
import org.objectweb.asm.tree.ClassNode;
import org.objectweb.asm.tree.InsnList;
import org.objectweb.asm.tree.MethodInsnNode;
import org.objectweb.asm.tree.MethodNode;
import org.objectweb.asm.tree.VarInsnNode;

/**
 * Inserts read-only callbacks around MTS force calculation and after ground operations.
 */
public final class RealisticIVTransformer implements IClassTransformer {
    private static final String TARGET =
            "minecrafttransportsimulator.entities.instances.AEntityVehicleD_Moving";
    private static final String TARGET_INTERNAL = TARGET.replace('.', '/');
    private static final String HOOK = "dev/realisticiv/integration/MtsPhysicsHook";

    @Override
    public byte[] transform(String name, String transformedName, byte[] basicClass) {
        if (basicClass == null
                || !(TARGET.equals(name) || TARGET.equals(transformedName))) {
            return basicClass;
        }

        try {
            ClassNode classNode = new ClassNode(Opcodes.ASM5);
            new ClassReader(basicClass).accept(classNode, ClassReader.EXPAND_FRAMES);
            boolean forceHookInjected = false;
            boolean groundHookInjected = false;

            for (MethodNode method : classNode.methods) {
                if (!"update".equals(method.name) || !"()V".equals(method.desc)) continue;
                for (AbstractInsnNode instruction = method.instructions.getFirst();
                     instruction != null; instruction = instruction.getNext()) {
                    if (!(instruction instanceof MethodInsnNode)) continue;
                    MethodInsnNode call = (MethodInsnNode) instruction;
                    if (!TARGET_INTERNAL.equals(call.owner) || !"()V".equals(call.desc)) continue;

                    if ("getForcesAndMotions".equals(call.name) && !forceHookInjected) {
                        InsnList before = new InsnList();
                        before.add(new VarInsnNode(Opcodes.ALOAD, 0));
                        before.add(new MethodInsnNode(Opcodes.INVOKESTATIC, HOOK,
                                "beforeMtsForces", "(Ljava/lang/Object;)V", false));
                        method.instructions.insertBefore(instruction, before);

                        InsnList after = new InsnList();
                        after.add(new VarInsnNode(Opcodes.ALOAD, 0));
                        after.add(new MethodInsnNode(Opcodes.INVOKESTATIC, HOOK,
                                "afterMtsForces", "(Ljava/lang/Object;)V", false));
                        method.instructions.insert(instruction, after);
                        forceHookInjected = true;
                    } else if ("performGroundOperations".equals(call.name) && !groundHookInjected) {
                        // Do not insert a conditional branch into MTS update(): its control-flow
                        // frames differ across supported MTS builds and can fail Java 8 verification.
                        // Keep stock ground operations intact; observe the completed operation only.
                        InsnList afterGround = new InsnList();
                        afterGround.add(new VarInsnNode(Opcodes.ALOAD, 0));
                        afterGround.add(new MethodInsnNode(Opcodes.INVOKESTATIC, HOOK,
                                "afterMtsGroundOperations", "(Ljava/lang/Object;)V", false));
                        method.instructions.insert(instruction, afterGround);
                        groundHookInjected = true;
                    }
                }
            }

            if (!forceHookInjected) {
                System.err.println("[RealisticIV] MTS force hook point was not found; "
                        + "leaving original MTS bytecode unchanged.");
                return basicClass;
            }
            if (!groundHookInjected) {
                System.err.println("[RealisticIV] MTS ground-operation hook point was not found; "
                        + "installing force telemetry only.");
            }

            ClassWriter writer = new ClassWriter(ClassWriter.COMPUTE_FRAMES | ClassWriter.COMPUTE_MAXS);
            classNode.accept(writer);
            MtsTransformerStatus.markInstalled();
            System.out.println("[RealisticIV] Installed MTS pre/post-force hooks"
                    + (groundHookInjected ? " and post-ground telemetry hook." : "."));
            return writer.toByteArray();
        } catch (Throwable error) {
            System.err.println("[RealisticIV] Could not transform MTS vehicle update; "
                    + "leaving original bytecode unchanged: " + error);
            return basicClass;
        }
    }
}
