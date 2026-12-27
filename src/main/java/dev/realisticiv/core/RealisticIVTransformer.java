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
 * Inserts a read-only callback after MTS has refreshed ground contacts and
 * immediately before and after its own force calculation.
 */
public final class RealisticIVTransformer implements IClassTransformer {
    private static final String TARGET =
            "minecrafttransportsimulator.entities.instances.AEntityVehicleD_Moving";
    private static final String TARGET_INTERNAL = TARGET.replace('.', '/');
    private static final String HOOK =
            "dev/realisticiv/integration/MtsPhysicsHook";

    @Override
    public byte[] transform(String name, String transformedName, byte[] basicClass) {
        if (basicClass == null
                || !(TARGET.equals(name) || TARGET.equals(transformedName))) {
            return basicClass;
        }

        try {
            ClassNode classNode = new ClassNode(Opcodes.ASM5);
            new ClassReader(basicClass).accept(classNode, 0);
            boolean injected = false;

            for (MethodNode method : classNode.methods) {
                if (!"update".equals(method.name) || !"()V".equals(method.desc)) {
                    continue;
                }
                for (AbstractInsnNode instruction = method.instructions.getFirst();
                     instruction != null; instruction = instruction.getNext()) {
                    if (!(instruction instanceof MethodInsnNode)) continue;
                    MethodInsnNode call = (MethodInsnNode) instruction;
                    if ("getForcesAndMotions".equals(call.name)
                            && "()V".equals(call.desc)
                            && TARGET_INTERNAL.equals(call.owner)) {
                        InsnList hook = new InsnList();
                        hook.add(new VarInsnNode(Opcodes.ALOAD, 0));
                        hook.add(new MethodInsnNode(Opcodes.INVOKESTATIC, HOOK,
                                "beforeMtsForces", "(Ljava/lang/Object;)V", false));
                        method.instructions.insertBefore(instruction, hook);
                        InsnList afterHook = new InsnList();
                        afterHook.add(new VarInsnNode(Opcodes.ALOAD, 0));
                        afterHook.add(new MethodInsnNode(Opcodes.INVOKESTATIC, HOOK,
                                "afterMtsForces", "(Ljava/lang/Object;)V", false));
                        method.instructions.insert(instruction, afterHook);
                        injected = true;
                        break;
                    }
                }
            }

            if (!injected) {
                System.err.println("[RealisticIV] MTS update hook point was not found; "
                        + "leaving original MTS bytecode unchanged.");
                return basicClass;
            }

            ClassWriter writer = new ClassWriter(ClassWriter.COMPUTE_MAXS);
            classNode.accept(writer);
            MtsTransformerStatus.markInstalled();
            System.out.println("[RealisticIV] Installed MTS 24.0.0 pre/post-force hooks.");
            return writer.toByteArray();
        } catch (Throwable error) {
            System.err.println("[RealisticIV] Could not transform MTS vehicle update; "
                    + "leaving original bytecode unchanged: " + error);
            return basicClass;
        }
    }
}
