//! Rust implementation corresponding to:
//! - Java class: `btools.expressions.BExpression`
//! - Java source: `https://github.com/abrensch/brouter/blob/master/brouter-expressions/src/main/java/btools/expressions/BExpression.java`
//!
//! # Summary
//! Abstract syntax tree (AST) nodes and constant folding optimizations for BRouter profiles.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinaryOp {
    Or,
    And,
    Xor,
    Add,
    Sub,
    Multiply,
    Divide,
    Max,
    Min,
    Equal,
    Greater,
    Lesser,
}

impl BinaryOp {
    pub fn eval(&self, v1: f32, v2: f32) -> f32 {
        match self {
            BinaryOp::Or => {
                if v1 != 0.0 || v2 != 0.0 {
                    1.0
                } else {
                    0.0
                }
            }
            BinaryOp::And => {
                if v1 != 0.0 && v2 != 0.0 {
                    1.0
                } else {
                    0.0
                }
            }
            BinaryOp::Xor => {
                if (v1 != 0.0) ^ (v2 != 0.0) {
                    1.0
                } else {
                    0.0
                }
            }
            BinaryOp::Add => v1 + v2,
            BinaryOp::Sub => v1 - v2,
            BinaryOp::Multiply => v1 * v2,
            BinaryOp::Divide => {
                if v2 == 0.0 {
                    0.0
                } else {
                    v1 / v2
                }
            }
            BinaryOp::Max => v1.max(v2),
            BinaryOp::Min => v1.min(v2),
            BinaryOp::Equal => {
                if v1 == v2 {
                    1.0
                } else {
                    0.0
                }
            }
            BinaryOp::Greater => {
                if v1 > v2 {
                    1.0
                } else {
                    0.0
                }
            }
            BinaryOp::Lesser => {
                if v1 < v2 {
                    1.0
                } else {
                    0.0
                }
            }
        }
    }
}

/// Profile expression AST node.
///
/// Corresponds to Java class `btools.expressions.BExpression`.
#[derive(Debug, Clone, PartialEq)]
pub enum BExpr {
    /// Literal float constant.
    Number(f32),
    /// Local or inherited variable reference by index in the context array.
    Variable(usize),
    /// Foreign context variable reference (for example, `way:highway` accessed inside `node` context).
    ForeignVariable {
        context: String,
        var_name: String,
        var_idx: usize,
    },
    /// Numerical tag extraction via `v:<tag>` (e.g. `v:maxspeed`).
    VariableGet(usize),
    /// Tag match test against a set of allowed enumerated value indices.
    Lookup {
        name_idx: usize,
        allowed_values: Vec<i32>,
    },
    /// Logical negation (`not <expr>`).
    Not(Box<BExpr>),
    /// Binary arithmetic, logical, or comparison operator.
    Binary {
        op: BinaryOp,
        left: Box<BExpr>,
        right: Box<BExpr>,
    },
    /// Ternary conditional (`switch <cond> <then> <else>` or `if <cond> then <then> else <else>`).
    Switch {
        cond: Box<BExpr>,
        then_expr: Box<BExpr>,
        else_expr: Box<BExpr>,
    },
    /// Assignment of evaluated expression result to local variable index.
    Assign { var_idx: usize, expr: Box<BExpr> },
}

/// Flat stack-machine instruction compiled from [`BExpr`] for fast non-recursive evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Op {
    PushNum(f32),
    LoadVar(u32),
    LoadForeignVar(u32),
    LoadTagVal(u32),
    LookupOne { name_idx: u32, value: i32 },
    LookupTwo { name_idx: u16, v0: i32, v1: i32 },
    LookupSlice { name_idx: u32, start: u32, len: u32 },
    Not,
    ToBool,
    Binary(BinaryOp),
    OrShortCircuit(u32),
    AndShortCircuit(u32),
    JumpIfZero(u32),
    Jump(u32),
    StoreVarPop(u32),
    StoreVarPeek(u32),
    Pop,
}

/// Compiled flat bytecode representation of a [`super::parser::ContextBlock`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CompiledProgram {
    pub ops: Vec<Op>,
    pub lookup_pool: Vec<i32>,
    pub max_stack: usize,
}

impl CompiledProgram {
    /// Compiles a list of context statements into flat stack-machine bytecode.
    pub fn compile(statements: &[BExpr]) -> Self {
        let mut compiler = ProgramCompiler {
            ops: Vec::with_capacity(statements.len() * 8),
            lookup_pool: Vec::new(),
            cur_stack: 0,
            max_stack: 0,
        };
        for stmt in statements {
            compiler.compile_statement(stmt);
        }
        CompiledProgram {
            ops: compiler.ops,
            lookup_pool: compiler.lookup_pool,
            max_stack: compiler.max_stack,
        }
    }
}

struct ProgramCompiler {
    ops: Vec<Op>,
    lookup_pool: Vec<i32>,
    cur_stack: usize,
    max_stack: usize,
}

impl ProgramCompiler {
    #[inline]
    fn push_stack(&mut self) {
        self.cur_stack += 1;
        if self.cur_stack > self.max_stack {
            self.max_stack = self.cur_stack;
        }
    }

    #[inline]
    fn pop_stack(&mut self) {
        self.cur_stack = self.cur_stack.saturating_sub(1);
    }

    fn compile_statement(&mut self, stmt: &BExpr) {
        match stmt {
            BExpr::Assign { var_idx, expr } => {
                self.compile_expr(expr);
                self.ops.push(Op::StoreVarPop(*var_idx as u32));
                self.pop_stack();
            }
            other => {
                self.compile_expr(other);
                self.ops.push(Op::Pop);
                self.pop_stack();
            }
        }
    }

    fn compile_expr(&mut self, expr: &BExpr) {
        match expr {
            BExpr::Number(n) => {
                self.ops.push(Op::PushNum(*n));
                self.push_stack();
            }
            BExpr::Variable(idx) => {
                self.ops.push(Op::LoadVar(*idx as u32));
                self.push_stack();
            }
            BExpr::ForeignVariable { var_idx, .. } => {
                self.ops.push(Op::LoadForeignVar(*var_idx as u32));
                self.push_stack();
            }
            BExpr::VariableGet(name_idx) => {
                self.ops.push(Op::LoadTagVal(*name_idx as u32));
                self.push_stack();
            }
            BExpr::Lookup {
                name_idx,
                allowed_values,
            } => {
                match allowed_values.as_slice() {
                    [] => self.ops.push(Op::PushNum(0.0)),
                    &[v0] => self.ops.push(Op::LookupOne {
                        name_idx: *name_idx as u32,
                        value: v0,
                    }),
                    &[v0, v1] if *name_idx <= u16::MAX as usize => self.ops.push(Op::LookupTwo {
                        name_idx: *name_idx as u16,
                        v0,
                        v1,
                    }),
                    vals => {
                        let start = self.lookup_pool.len() as u32;
                        self.lookup_pool.extend_from_slice(vals);
                        self.ops.push(Op::LookupSlice {
                            name_idx: *name_idx as u32,
                            start,
                            len: vals.len() as u32,
                        });
                    }
                }
                self.push_stack();
            }
            BExpr::Not(inner) => {
                self.compile_expr(inner);
                self.ops.push(Op::Not);
            }
            BExpr::Binary { op, left, right } => match op {
                BinaryOp::Or if !right.has_assign() => {
                    self.compile_expr(left);
                    let sc_pos = self.ops.len();
                    self.ops.push(Op::OrShortCircuit(0));
                    self.pop_stack();
                    self.compile_expr(right);
                    if !right.is_boolean() {
                        self.ops.push(Op::ToBool);
                    }
                    let end_pc = self.ops.len() as u32;
                    self.ops[sc_pos] = Op::OrShortCircuit(end_pc);
                }
                BinaryOp::And if !right.has_assign() => {
                    self.compile_expr(left);
                    let sc_pos = self.ops.len();
                    self.ops.push(Op::AndShortCircuit(0));
                    self.pop_stack();
                    self.compile_expr(right);
                    if !right.is_boolean() {
                        self.ops.push(Op::ToBool);
                    }
                    let end_pc = self.ops.len() as u32;
                    self.ops[sc_pos] = Op::AndShortCircuit(end_pc);
                }
                _ => {
                    self.compile_expr(left);
                    self.compile_expr(right);
                    self.ops.push(Op::Binary(*op));
                    self.pop_stack();
                }
            },
            BExpr::Switch {
                cond,
                then_expr,
                else_expr,
            } => {
                self.compile_expr(cond);
                let jz_pos = self.ops.len();
                self.ops.push(Op::JumpIfZero(0));
                self.pop_stack();
                let base_stack = self.cur_stack;

                self.compile_expr(then_expr);
                let jmp_pos = self.ops.len();
                self.ops.push(Op::Jump(0));

                let else_pc = self.ops.len() as u32;
                self.ops[jz_pos] = Op::JumpIfZero(else_pc);
                self.cur_stack = base_stack;
                self.compile_expr(else_expr);

                let end_pc = self.ops.len() as u32;
                self.ops[jmp_pos] = Op::Jump(end_pc);
            }
            BExpr::Assign { var_idx, expr } => {
                self.compile_expr(expr);
                self.ops.push(Op::StoreVarPeek(*var_idx as u32));
            }
        }
    }
}

impl BExpr {
    /// Returns true if this expression subtree contains any `Assign` node.
    pub fn has_assign(&self) -> bool {
        match self {
            BExpr::Assign { .. } => true,
            BExpr::Not(e) => e.has_assign(),
            BExpr::Binary { left, right, .. } => left.has_assign() || right.has_assign(),
            BExpr::Switch {
                cond,
                then_expr,
                else_expr,
            } => cond.has_assign() || then_expr.has_assign() || else_expr.has_assign(),
            _ => false,
        }
    }

    /// Returns true if evaluating this expression can only produce `0.0` or `1.0`.
    pub fn is_boolean(&self) -> bool {
        match self {
            BExpr::Number(n) => *n == 0.0 || *n == 1.0,
            BExpr::Lookup { .. } | BExpr::Not(_) => true,
            BExpr::Binary { op, .. } => matches!(
                op,
                BinaryOp::Or
                    | BinaryOp::And
                    | BinaryOp::Xor
                    | BinaryOp::Equal
                    | BinaryOp::Greater
                    | BinaryOp::Lesser
            ),
            BExpr::Switch {
                then_expr,
                else_expr,
                ..
            } => then_expr.is_boolean() && else_expr.is_boolean(),
            BExpr::Assign { expr, .. } => expr.is_boolean(),
            _ => false,
        }
    }

    /// Attempts constant folding and AST simplification matching BExpression.tryCollapse / tryEvaluateConstant.
    pub fn optimize(self) -> Self {
        match self {
            BExpr::Not(e) => {
                let opt = e.optimize();
                if let BExpr::Number(n) = opt {
                    BExpr::Number(if n == 0.0 { 1.0 } else { 0.0 })
                } else {
                    BExpr::Not(Box::new(opt))
                }
            }
            BExpr::Binary { op, left, right } => {
                let opt_l = left.optimize();
                let opt_r = right.optimize();

                // If both are numbers, fold
                if let (BExpr::Number(n1), BExpr::Number(n2)) = (&opt_l, &opt_r) {
                    return BExpr::Number(op.eval(*n1, *n2));
                }

                // Short-circuit / identity simplifications
                match op {
                    BinaryOp::Or => {
                        if let BExpr::Number(n) = opt_l {
                            if n != 0.0 {
                                return BExpr::Number(1.0);
                            }
                            if opt_r.is_boolean() {
                                return opt_r;
                            }
                        }
                        if let BExpr::Number(n) = opt_r {
                            if n != 0.0 {
                                return BExpr::Number(1.0);
                            }
                            if opt_l.is_boolean() {
                                return opt_l;
                            }
                        }
                    }
                    BinaryOp::And => {
                        if let BExpr::Number(n) = opt_l {
                            if n == 0.0 {
                                return BExpr::Number(0.0);
                            }
                            if opt_r.is_boolean() {
                                return opt_r;
                            }
                        }
                        if let BExpr::Number(n) = opt_r {
                            if n == 0.0 {
                                return BExpr::Number(0.0);
                            }
                            if opt_l.is_boolean() {
                                return opt_l;
                            }
                        }
                    }
                    BinaryOp::Add => {
                        if let BExpr::Number(n) = opt_l {
                            if n == 0.0 {
                                return opt_r;
                            }
                        }
                        if let BExpr::Number(n) = opt_r {
                            if n == 0.0 {
                                return opt_l;
                            }
                        }
                    }
                    _ => {}
                }

                BExpr::Binary {
                    op,
                    left: Box::new(opt_l),
                    right: Box::new(opt_r),
                }
            }
            BExpr::Switch {
                cond,
                then_expr,
                else_expr,
            } => {
                let opt_c = cond.optimize();
                let opt_t = then_expr.optimize();
                let opt_e = else_expr.optimize();

                if let BExpr::Number(c) = opt_c {
                    if c != 0.0 {
                        opt_t
                    } else {
                        opt_e
                    }
                } else {
                    BExpr::Switch {
                        cond: Box::new(opt_c),
                        then_expr: Box::new(opt_t),
                        else_expr: Box::new(opt_e),
                    }
                }
            }
            BExpr::Assign { var_idx, expr } => BExpr::Assign {
                var_idx,
                expr: Box::new(expr.optimize()),
            },
            other => other,
        }
    }

    /// Returns true if this expression subtree references any `ForeignVariable`.
    pub fn has_foreign_variable(&self) -> bool {
        match self {
            BExpr::ForeignVariable { .. } => true,
            BExpr::Not(e) => e.has_foreign_variable(),
            BExpr::Binary { left, right, .. } => {
                left.has_foreign_variable() || right.has_foreign_variable()
            }
            BExpr::Switch {
                cond,
                then_expr,
                else_expr,
            } => {
                cond.has_foreign_variable()
                    || then_expr.has_foreign_variable()
                    || else_expr.has_foreign_variable()
            }
            BExpr::Assign { expr, .. } => expr.has_foreign_variable(),
            _ => false,
        }
    }

    /// Appends unique `var_idx` values of any `ForeignVariable` referenced in this expression subtree.
    pub fn collect_foreign_vars(&self, out: &mut Vec<usize>) {
        match self {
            BExpr::ForeignVariable { var_idx, .. } => {
                if !out.contains(var_idx) {
                    out.push(*var_idx);
                }
            }
            BExpr::Not(e) => e.collect_foreign_vars(out),
            BExpr::Binary { left, right, .. } => {
                left.collect_foreign_vars(out);
                right.collect_foreign_vars(out);
            }
            BExpr::Switch {
                cond,
                then_expr,
                else_expr,
            } => {
                cond.collect_foreign_vars(out);
                then_expr.collect_foreign_vars(out);
                else_expr.collect_foreign_vars(out);
            }
            BExpr::Assign { expr, .. } => expr.collect_foreign_vars(out),
            _ => {}
        }
    }
}
